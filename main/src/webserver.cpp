#include "webserver.hpp"
#include "robot.hpp"
#include "collision.hpp"
#include "controller.hpp"
#include "odometry.hpp"
#include "spatialmap.hpp"
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cstdarg>
#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_wifi.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

extern volatile uint8_t autoMode;
extern volatile uint8_t mappingEnabled;
extern Robot robot;
extern CollisionManager* collision;
extern RobotController* controller;
extern Odometry* odometry;
extern SpatialMap* spatialMap;

static const char* TAG = "WEB_SERVER";

struct __attribute__((packed)) MapBinaryHeader {
    uint16_t width;
    uint16_t height;
    float    cellSize_mm;
    float    robotX_mm;
    float    robotY_mm;
    float    robotTheta_rad;
};

/* =========================================================================
 * BUFOR KOŁOWY NA LOGI SERIAL / ESP_LOG (4 KB)
 * ========================================================================= */
static constexpr size_t LOG_BUF_SIZE = 4096;
static char s_logBuf[LOG_BUF_SIZE];
static size_t s_logHead = 0;
static size_t s_logCount = 0;
static portMUX_TYPE s_logMux = portMUX_INITIALIZER_UNLOCKED;
static vprintf_like_t s_origVprintf = nullptr;

static void logBufAppend(const char* data, int len) {
    if (len <= 0) return;
    portENTER_CRITICAL(&s_logMux);
    for (int i = 0; i < len; i++) {
        s_logBuf[s_logHead] = data[i];
        s_logHead = (s_logHead + 1) % LOG_BUF_SIZE;
        if (s_logCount < LOG_BUF_SIZE) s_logCount++;
    }
    portEXIT_CRITICAL(&s_logMux);
}

static int webLogVprintfHook(const char* fmt, va_list args) {
    char tmp[256];
    va_list argsCopy;
    va_copy(argsCopy, args);
    int len = vsnprintf(tmp, sizeof(tmp), fmt, argsCopy);
    va_end(argsCopy);

    if (len > 0) {
        logBufAppend(tmp, (len < (int)sizeof(tmp)) ? len : (int)sizeof(tmp) - 1);
    }
    return s_origVprintf ? s_origVprintf(fmt, args) : vprintf(fmt, args);
}

void webLog(const char* fmt, ...) {
    char tmp[256];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(tmp, sizeof(tmp), fmt, args);
    va_end(args);

    if (len > 0) {
        int safeLen = (len < (int)sizeof(tmp)) ? len : (int)sizeof(tmp) - 1;
        logBufAppend(tmp, safeLen);
        fwrite(tmp, 1, safeLen, stdout);
    }
}

/* =========================================================================
 * STRONA HTML + JS
 * ========================================================================= */
static const char INDEX_HTML[] = R"rawliteral(
<!DOCTYPE html><html lang='pl'><head><meta charset='UTF-8'>
<meta name='viewport' content='width=device-width, initial-scale=1.0'>
<title>ROOMBOBER - SLAM, Mapa & Odometria</title>
<style>
body{font-family:sans-serif;text-align:center;background:#121212;color:#eee;margin:12px;}
.btn-auto{padding:11px 20px;font-size:15px;margin-bottom:10px;border:none;border-radius:8px;background:#424242;color:#fff;cursor:pointer;font-weight:bold;}
button{padding:10px 14px;font-size:14px;margin:4px;border:none;border-radius:8px;background:#2979ff;color:#fff;cursor:pointer;}
button:active{background:#1565c0;}
.btn-sm{padding:6px 12px;font-size:13px;}
.btn-red{background:#d50000;}
.btn-green{background:#2e7d32;}
#st{margin:8px 0 0;color:#00e676;font-weight:bold;font-size:13px;}
.panel{background:#1e1e1e;border:1px solid #333;border-radius:10px;padding:12px;margin:10px auto;max-width:800px;}
.panel h3{margin:0 0 10px;font-size:15px;color:#90caf9;border-bottom:1px solid #333;padding-bottom:6px;}
.cards{display:flex;justify-content:space-around;flex-wrap:wrap;gap:8px;}
.card{background:#262626;padding:10px;border-radius:8px;min-width:130px;flex:1;border:2px solid transparent;}
.val{font-size:20px;font-weight:bold;color:#00e676;margin:4px 0;}
.badge{display:inline-block;padding:4px 10px;border-radius:6px;font-weight:bold;font-size:12px;background:#333;}
.ok{background:#1b5e20;color:#a5d6a7;}
.warn{background:#e65100;color:#ffe0b2;}
.crit{background:#b71c1c;color:#ffcdd2;}
.off{color:#ff5252;}
.sys-bar{display:flex;justify-content:space-around;flex-wrap:wrap;gap:8px;font-size:12px;color:#bdbdbd;}
.cfg-row{display:flex;justify-content:center;align-items:center;flex-wrap:wrap;gap:10px;margin-top:8px;font-size:13px;}
label{display:inline-flex;align-items:center;gap:4px;cursor:pointer;}
select,input[type=number]{padding:5px;background:#333;color:#fff;border:1px solid #555;border-radius:4px;text-align:center;}
input[type=number]{width:68px;}
table{width:100%;border-collapse:collapse;margin-top:6px;font-size:13px;}
th,td{padding:5px;text-align:center;border-bottom:1px solid #2c2c2c;}
.compass{display:inline-flex;align-items:center;justify-content:center;width:44px;height:44px;border-radius:50%;border:2px solid #90caf9;font-size:22px;font-weight:bold;color:#00e676;}
.hint{font-size:12px;color:#aaa;margin-top:6px;}
#mapCanvas{background:#22252a;border:2px solid #444;border-radius:6px;max-width:100%;height:auto;image-rendering:pixelated;}
.legend{display:flex;justify-content:center;gap:14px;font-size:12px;margin:6px 0;flex-wrap:wrap;}
.dot{display:inline-block;width:12px;height:12px;border-radius:2px;vertical-align:middle;margin-right:4px;}
.pills{display:flex;flex-wrap:wrap;justify-content:center;gap:6px;margin:6px 0;}
.pill{padding:4px 9px;border-radius:5px;font-size:12px;background:#2a2a2a;color:#888;border:1px solid #3a3a3a;}
.pill.active{background:#00e676;color:#121212;font-weight:bold;border-color:#00e676;}
.pill.active-warn{background:#ff9100;color:#121212;font-weight:bold;border-color:#ff9100;}
#serialBox{background:#0a0a0a;color:#00e676;font-family:monospace;font-size:12px;text-align:left;padding:10px;border-radius:6px;border:1px solid #333;height:220px;overflow-y:auto;white-space:pre-wrap;word-break:break-all;margin:8px 0 0;}
</style></head><body>

<h2>ROOMBOBER - Panel SLAM &amp; Diagnostyki</h2>

<div class="panel">
    <div class="sys-bar">
        <span>Stan FSM: <b id="fsm" style="color:#fff;">--</b></span>
        <span>Wi-Fi: <b id="rssi">--</b> dBm</span>
        <span>RAM: <b id="ram">--</b> KB</span>
        <span>PSRAM: <b id="psram">--</b> KB</span>
        <span>Uptime: <b id="up">--</b> s</span>
    </div>
</div>

<div class="panel">
    <h3>Warstwa 3: Mapa Przestrzeni 2D (PSRAM)</h3>
    <canvas id="mapCanvas" width="440" height="440"></canvas>
    <div class="legend">
        <span><i class="dot" style="background:#22252a;border:1px solid #555;"></i>Nieodkryte (<b id="mUnk">0</b>)</span>
        <span><i class="dot" style="background:#e8eef5;"></i>Wolne (<b id="mFree">0</b>)</span>
        <span><i class="dot" style="background:#ff1744;"></i>Przeszkoda (<b id="mOcc">0</b>)</span>
        <span><i class="dot" style="background:#00e676;border-radius:50%;"></i>Robot</span>
        <span>Pamięć: <b id="mMem">--</b></span>
    </div>
    <div class="cfg-row" style="border-top:1px solid #333;padding-top:8px;">
        <label><input type="checkbox" id="mapEn"> Mapowanie aktywne</label>
        <label><input type="checkbox" id="mapAutoRef" checked> Auto-podgląd (2 Hz)</label>
        <button class="btn-sm" onclick="pollMap(true)">Odśwież teraz</button>
        <button class="btn-sm btn-red" onclick="clearMap()">Wyczyść mapę</button>
    </div>
    <div class="cfg-row" style="border-top:1px solid #333;padding-top:8px;">
        Format:
        <select id="mapExpMode">
            <option value="rays">Typ A: Wektory pomiarów (rays)</option>
            <option value="grid">Typ B: Surowa siatka (grid)</option>
        </select>
        <button class="btn-sm btn-green" onclick="exportMap(false)">Pobierz .txt</button>
        <button class="btn-sm" onclick="exportMap(true)">Wyślij na COM</button>
        <button class="btn-sm" style="background:#6a1b9a;" onclick="mapNvs('save')">Zapisz NVS</button>
        <button class="btn-sm" style="background:#4527a0;" onclick="mapNvs('load')">Wczytaj NVS</button>
    </div>
    <div class="cfg-row">
        Kratki X (Przód): <input id="mapW" type="number" min="20" max="600" step="10">
        Kratki Y (Boki): <input id="mapH" type="number" min="20" max="600" step="10">
        Rozmiar kratki [mm]: <input id="mapCell" type="number" min="10" max="500" step="5">
        <button class="btn-sm btn-green" onclick="saveMapCfg()">Zastosuj wymiary</button>
    </div>
</div>

<div class="panel">
    <h3>Sterowanie (Klawiatura: W/A/S/D, Łuki: Q/E, Spacja = STOP)</h3>
    <div><button id='autoBtn' class='btn-auto' onclick='toggleAuto()'>Tryb Auto: Ładowanie...</button></div>
    <div>
        <button onclick="cmd('turn_left')" style="background:#00838f;">Łuk L (Q)</button>
        <button onclick="cmd('fwd')">Przód (W)</button>
        <button onclick="cmd('turn_right')" style="background:#00838f;">Łuk P (E)</button><br>
        <button onclick="cmd('left')">Obrót L (A)</button>
        <button onclick="cmd('stop')" class="btn-red">STOP (Spacja)</button>
        <button onclick="cmd('right')">Obrót P (D)</button><br>
        <button onclick="cmd('back')">Tył (S)</button>
    </div>
    <div class="cfg-row" style="border-top:1px solid #333;padding-top:8px;">
        <button class="btn-sm" onclick="cmd('speeddown')">- 10%</button>
        <span>Prędkość ręczna: <b id="spd" style="color:#00e676;">--</b></span>
        <button class="btn-sm" onclick="cmd('speedup')">+ 10%</button>
    </div>
    <div id='st'>Gotowy</div>
</div>

<div class="panel">
    <h3>Warstwa 2: Odometria &amp; Asystent Kalibracji</h3>
    <div class="cards">
        <div class="card"><b>X [mm]</b><div id="odomX" class="val">0.0</div></div>
        <div class="card"><b>Y [mm]</b><div id="odomY" class="val">0.0</div></div>
        <div class="card">
            <b>Kąt θ [°]</b>
            <div style="display:flex;align-items:center;justify-content:center;gap:10px;">
                <span id="odomTh" class="val">0.0°</span>
                <div class="compass"><span id="compassArrow" style="display:inline-block;">↑</span></div>
            </div>
        </div>
        <div class="card"><b>Dystans / V</b><div id="odomDist" class="val">0.00 m</div><small id="odomVel">0 mm/s | 0 °/s</small></div>
    </div>

    <div class="cfg-row" style="border-top:1px solid #333;padding-top:8px;">
        Średnica koła [mm]: <input id="odDia" type="number" step="0.5" oninput="updateTickCalc()">
        Rozstaw kół [mm]: <input id="odBase" type="number" step="0.5" oninput="updateTickCalc()">
        Imp/obr L: <input id="odTicksL" type="number" step="1" oninput="updateTickCalc()">
        Imp/obr R: <input id="odTicksR" type="number" step="1" oninput="updateTickCalc()">
    </div>
    <div class="cfg-row">
        <label><input type="checkbox" id="odInvL"> Odwróć enkoder L</label>
        <label><input type="checkbox" id="odInvR"> Odwróć enkoder P</label>
        <button class="btn-sm" onclick="saveOdomCfg()">Zapisz kalibrację</button>
        <button class="btn-sm btn-red" onclick="resetOdom()">Resetuj pozycję i enkodery (0, 0, 0°)</button>
    </div>

    <div class="cfg-row" style="border-top:1px solid #333;padding-top:8px;background:#242424;padding:8px;border-radius:6px;">
        <b>Auto-kalibracja po resecie:</b>
        Dystans prosto [mm]: <input id="calDist" type="number" value="1000" step="50">
        <button class="btn-sm btn-green" onclick="calcTicksFromDist()">Wylicz Imp/obr</button>
        Obrót w miejscu [°]: <input id="calDeg" type="number" value="360" step="45">
        <button class="btn-sm btn-green" onclick="calcBaseFromTurn()">Wylicz Rozstaw</button>
    </div>

    <div class="hint" id="tickCalcOut">
        Przelicznik impulsów do controller.cpp: --
    </div>
</div>

<div class="panel">
    <h3>Strategia Omijania &amp; Parametry Jazdy Auto</h3>
    <div class="cfg-row">
        Strategia:
        <select id="stratSel">
            <option value="0">0: STOP_ONLY (Tylko zatrzymaj)</option>
            <option value="1">1: CLASSIC_REV_TURN (Cofnij i obróć)</option>
            <option value="2">2: SMART_OPEN_SPACE (Skręt w wolne miejsce)</option>
            <option value="3">3: SMOOTH_ARC (Własny driveAuto na enkoderach)</option>
        </select>
    </div>
    <div class="cfg-row">
        Cofanie [ms]: <input id="ctrlRevMs" type="number" step="50">
        Obrót [ms]: <input id="ctrlTurnMs" type="number" step="50">
        V jazdy: <input id="ctrlCruise" type="number" step="0.05" min="0.1" max="1">
        V wolna: <input id="ctrlSlow" type="number" step="0.05" min="0.1" max="1">
        V cofania: <input id="ctrlRevSpd" type="number" step="0.05" min="0.1" max="1">
        V obrotu: <input id="ctrlTrnSpd" type="number" step="0.05" min="0.1" max="1">
        <button class="btn-sm" onclick="saveCtrlCfg()">Zapisz manewr</button>
    </div>
</div>

<div class="panel">
    <h3>Warstwa 1: Kolizje, Zderzaki &amp; Wyłączanie Czujników</h3>
    <div class="cards">
        <div class="card"><b>Zderzak Lewy</b><div id="bmpL" class="val">--</div></div>
        <div class="card"><b>Strefa Kolizji</b><div id="colSide" class="val">--</div><span id="slowBadge" class="badge">--</span></div>
        <div class="card"><b>Zderzak Prawy</b><div id="bmpR" class="val">--</div></div>
    </div>
    <div class="cfg-row" style="border-top:1px solid #333;padding-top:8px;">
        <label><input type="checkbox" id="enTof0"> ToF Lewy</label>
        <label><input type="checkbox" id="enTof1"> ToF Środek</label>
        <label><input type="checkbox" id="enTof2"> ToF Prawy</label>
        <label><input type="checkbox" id="enBmpL"> Zderzak L</label>
        <label><input type="checkbox" id="enBmpR"> Zderzak P</label>
        <label><input type="checkbox" id="enTofHard"> ToF Hard-Stop</label>
    </div>
    <div class="cfg-row">
        Hard Stop [mm]: <input id="cfgHard" type="number" step="5">
        Slow Zone [mm]: <input id="cfgSlow" type="number" step="10">
        Potwierdzenie ToF [ms]: <input id="cfgConfirm" type="number" step="20">
        <button class="btn-sm" onclick="saveColCfg()">Zapisz kolizje</button>
    </div>
</div>

<div class="panel">
    <h3>Czujniki ToF (VL53L0X) &amp; Napęd</h3>
    <div class="cards">
        <div class="card" id="card0"><b>Lewy (S0)</b><div id="d0" class="val">-- mm</div><small id="ok0">--</small></div>
        <div class="card" id="card1"><b>Środek (S1)</b><div id="d1" class="val">-- mm</div><small id="ok1">--</small></div>
        <div class="card" id="card2"><b>Prawy (S2)</b><div id="d2" class="val">-- mm</div><small id="ok2">--</small></div>
    </div>
    <div class="cards" style="margin-top:8px;">
        <div class="card"><b>Silnik Lewy</b><div>Stan: <b id="mL_st">--</b> | Imp: <b id="encL">0</b></div></div>
        <div class="card"><b>Silnik Prawy</b><div>Stan: <b id="mR_st">--</b> | Imp: <b id="encR">0</b></div></div>
    </div>
</div>

<div class="panel">
    <h3>Konfiguracja Pozycji Czujników ToF</h3>
    <table>
        <tr><th>Czujnik</th><th>X [mm]</th><th>Y [mm]</th><th>Kąt [°]</th><th>Akcja</th></tr>
        <tr><td>Lewy (0)</td><td><input id="x0" type="number" step="1"></td><td><input id="y0" type="number" step="1"></td><td><input id="a0" type="number" step="1"></td><td><button class="btn-sm" onclick="saveCfg(0)">Zapisz</button></td></tr>
        <tr><td>Środek (1)</td><td><input id="x1" type="number" step="1"></td><td><input id="y1" type="number" step="1"></td><td><input id="a1" type="number" step="1"></td><td><button class="btn-sm" onclick="saveCfg(1)">Zapisz</button></td></tr>
        <tr><td>Prawy (2)</td><td><input id="x2" type="number" step="1"></td><td><input id="y2" type="number" step="1"></td><td><input id="a2" type="number" step="1"></td><td><button class="btn-sm" onclick="saveCfg(2)">Zapisz</button></td></tr>
    </table>
</div>

<div class="panel">
    <h3>Debug Kontrolera: Stany FSM, Case'y Akcji &amp; Statusy</h3>
    <div style="font-size:12px;color:#aaa;margin-bottom:4px;">RobotState (FSM):</div>
    <div class="pills" id="fsmPills">
        <span class="pill" data-s="IDLE">0: IDLE</span>
        <span class="pill" data-s="MANUAL">1: MANUAL</span>
        <span class="pill" data-s="AUTO_DRIVE">2: AUTO_DRIVE</span>
        <span class="pill" data-s="AVOID_REVERSE">3: AVOID_REVERSE</span>
        <span class="pill" data-s="AVOID_TURN">4: AVOID_TURN</span>
        <span class="pill" data-s="BLOCKED_STOP">5: BLOCKED_STOP</span>
    </div>
    <div style="font-size:12px;color:#aaa;margin:8px 0 4px;">m_makingAction (case w driveAuto):</div>
    <div class="pills" id="actPills">
        <span class="pill" data-a="0">0: BRAK</span>
        <span class="pill" data-a="1">1: TURN_L</span>
        <span class="pill" data-a="2">2: TURN_R</span>
        <span class="pill" data-a="3">3: ROT_L</span>
        <span class="pill" data-a="4">4: ROT_R</span>
        <span class="pill" data-a="5">5: BACK_L</span>
        <span class="pill" data-a="6">6: BACK_R</span>
    </div>
    <div class="cards" style="margin-top:10px;">
        <div class="card"><b>Strategia</b><div id="dbgStrat" class="val" style="font-size:15px;">--</div></div>
        <div class="card"><b>Akcja (case)</b><div id="dbgAct" class="val" style="font-size:15px;">--</div></div>
        <div class="card"><b>m_valueBuffer</b><div id="dbgVBuf" class="val" style="font-size:18px;">0</div></div>
        <div class="card">
            <b>Flagi statusu</b>
            <div style="font-size:12px;margin-top:4px;line-height:1.6;">
                Wall: <b id="dbgWall">0</b> | NextTurn: <b id="dbgTurn">--</b><br>
                ManLatch: <b id="dbgLatch">0</b> | LastHit: <b id="dbgHit">--</b>
            </div>
        </div>
    </div>
</div>

<div class="panel">
    <h3>Serial Monitor (Logi ESP32 na żywo)</h3>
    <div class="cfg-row" style="margin-top:0;margin-bottom:6px;">
        <label><input type="checkbox" id="serAutoScroll" checked> Auto-przewijanie</label>
        <label><input type="checkbox" id="serPause"> Pauza</label>
        <button class="btn-sm" onclick="pollLogs(true)">Odśwież</button>
        <button class="btn-sm btn-red" onclick="clearLogs()">Wyczyść</button>
    </div>
    <pre id="serialBox">Oczekiwanie na logi...</pre>
</div>

<script>
const SIDE_NAMES = ['BRAK', 'LEWA', 'PRAWA', 'ŚRODEK'];
const offCanvas = document.createElement('canvas');
const offCtx = offCanvas.getContext('2d');
let cfgLoaded = false;
let lastEncL = 0, lastEncR = 0;
let mapBusy = false;

function updateAutoBtn(isOn) {
    let btn = document.getElementById('autoBtn');
    btn.style.background = isOn ? '#00e676' : '#424242';
    btn.style.color = isOn ? '#121212' : '#fff';
    btn.innerText = isOn ? 'Tryb Auto: WŁ' : 'Tryb Auto: WYŁ';
}

function updateTickCalc() {
    let dia  = parseFloat(document.getElementById('odDia').value) || 70;
    let base = parseFloat(document.getElementById('odBase').value) || 230;
    let tL   = parseFloat(document.getElementById('odTicksL').value) || 500;
    let tR   = parseFloat(document.getElementById('odTicksR').value) || 500;
    let tAvg = 0.5 * (tL + tR);

    let ticks10cm  = Math.round((100.0 / (Math.PI * dia)) * tAvg);
    let rot45      = Math.round((base * 45.0  / (360.0 * dia)) * tAvg);
    let rot90      = Math.round((base * 90.0  / (360.0 * dia)) * tAvg);
    let turn45     = rot45 * 2;
    let turn90     = rot90 * 2;

    document.getElementById('tickCalcOut').innerHTML =
        `<b>Przelicznik impulsów:</b> 10 cm prosto ≈ <b>${ticks10cm}</b> imp | ` +
        `Obrót w miejscu (rotate): 45° ≈ <b>${rot45}</b>, 90° ≈ <b>${rot90}</b> imp | ` +
        `Skręt 1 kołem (turn): 45° ≈ <b>${turn45}</b>, 90° ≈ <b>${turn90}</b> imp`;
}

function calcTicksFromDist() {
    let dist = parseFloat(document.getElementById('calDist').value);
    let dia  = parseFloat(document.getElementById('odDia').value);
    if (!dist || !dia || (Math.abs(lastEncL) < 10 && Math.abs(lastEncR) < 10)) {
        document.getElementById('st').innerText = 'Najpierw zresetuj odometrię i przejedź zadany dystans prosto!';
        return;
    }
    let revs = dist / (Math.PI * dia);
    if (Math.abs(lastEncL) >= 10) document.getElementById('odTicksL').value = (Math.abs(lastEncL) / revs).toFixed(1);
    if (Math.abs(lastEncR) >= 10) document.getElementById('odTicksR').value = (Math.abs(lastEncR) / revs).toFixed(1);
    updateTickCalc();
    document.getElementById('st').innerText = 'Wyliczono nowe Imp/obr — kliknij "Zapisz kalibrację"!';
}

function calcBaseFromTurn() {
    let deg = parseFloat(document.getElementById('calDeg').value);
    let dia = parseFloat(document.getElementById('odDia').value);
    let tL  = parseFloat(document.getElementById('odTicksL').value);
    let tR  = parseFloat(document.getElementById('odTicksR').value);
    let invL = document.getElementById('odInvL').checked ? -1 : 1;
    let invR = document.getElementById('odInvR').checked ? -1 : 1;
    if (!deg || !dia || !tL || !tR) return;

    let dsL = ((lastEncL * invL) / tL) * Math.PI * dia;
    let dsR = ((lastEncR * invR) / tR) * Math.PI * dia;
    let rad = Math.abs(deg) * Math.PI / 180.0;
    let newBase = Math.abs(dsR - dsL) / rad;

    if (newBase < 50 || newBase > 1000) {
        document.getElementById('st').innerText = 'Zbyt mały obrót lub złe znaki enkoderów — zresetuj i obróć robota!';
        return;
    }
    document.getElementById('odBase').value = newBase.toFixed(1);
    updateTickCalc();
    document.getElementById('st').innerText = `Wyliczono rozstaw kół: ${newBase.toFixed(1)} mm — kliknij "Zapisz kalibrację"!`;
}

function pollMap(force) {
    if (mapBusy) return;
    if (!force && !document.getElementById('mapAutoRef').checked) return;
    mapBusy = true;

    fetch('/api/map').then(r => {
        if (!r.ok) throw new Error('map error');
        return r.arrayBuffer();
    }).then(buf => {
        if (buf.byteLength < 20) return;
        const dv = new DataView(buf);
        const w = dv.getUint16(0, true);
        const h = dv.getUint16(2, true);
        const cellMm = dv.getFloat32(4, true);
        const robX = dv.getFloat32(8, true);
        const robY = dv.getFloat32(12, true);
        const robTh = dv.getFloat32(16, true);
        const grid = new Uint8Array(buf, 20);
        if (grid.length < w * h) return;

        // Orientacja: +X (przód) = GÓRA, +Y (lewo) = LEWO
        offCanvas.width = h;
        offCanvas.height = w;
        const img = offCtx.createImageData(h, w);
        const data = img.data;

        for (let gy = 0; gy < h; gy++) {
            const px = (h - 1) - gy;
            const rowOff = gy * w;
            for (let gx = 0; gx < w; gx++) {
                const py = (w - 1) - gx;
                const st = grid[rowOff + gx];
                const idx = (py * h + px) * 4;
                if (st === 1) {
                    data[idx] = 232; data[idx+1] = 238; data[idx+2] = 245; data[idx+3] = 255;
                } else if (st === 2) {
                    data[idx] = 255; data[idx+1] = 23;  data[idx+2] = 68;  data[idx+3] = 255;
                } else {
                    data[idx] = 34;  data[idx+1] = 37;  data[idx+2] = 42;  data[idx+3] = 255;
                }
            }
        }
        offCtx.putImageData(img, 0, 0);

        const canvas = document.getElementById('mapCanvas');
        const ctx = canvas.getContext('2d');
        ctx.imageSmoothingEnabled = false;
        ctx.clearRect(0, 0, canvas.width, canvas.height);
        ctx.drawImage(offCanvas, 0, 0, canvas.width, canvas.height);

        const scaleX = canvas.width / h;
        const scaleY = canvas.height / w;

        // Krzyżyk punktu startowego (0, 0)
        const ox = (h / 2.0) * scaleX;
        const oy = (w / 2.0) * scaleY;
        ctx.strokeStyle = 'rgba(144, 202, 249, 0.35)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(ox, 0); ctx.lineTo(ox, canvas.height);
        ctx.moveTo(0, oy); ctx.lineTo(canvas.width, oy);
        ctx.stroke();

        // Pozycja robota
        const fgx = (robX / cellMm) + (w / 2.0);
        const fgy = (robY / cellMm) + (h / 2.0);
        const rx = (h - fgy) * scaleX;
        const ry = (w - fgx) * scaleY;

        ctx.fillStyle = '#00e676';
        ctx.strokeStyle = '#000';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(rx, ry, Math.max(5, (160 / cellMm) * scaleX), 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        // Strzałka kierunku robota
        const dxScr = -Math.sin(robTh);
        const dyScr = -Math.cos(robTh);
        const arrowLen = Math.max(12, (240 / cellMm) * scaleX);
        ctx.strokeStyle = '#ffeb3b';
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.moveTo(rx, ry);
        ctx.lineTo(rx + dxScr * arrowLen, ry + dyScr * arrowLen);
        ctx.stroke();
    }).catch(() => {}).finally(() => { mapBusy = false; });
}

function pollTelemetry() {
    fetch('/api/tof').then(r=>r.json()).then(d => {
        if (!cfgLoaded) {
            for(let i=0; i<3; i++) {
                document.getElementById('x'+i).value = d.cfg[i].x;
                document.getElementById('y'+i).value = d.cfg[i].y;
                document.getElementById('a'+i).value = d.cfg[i].a;
            }
            document.getElementById('cfgHard').value = d.col.hard;
            document.getElementById('cfgSlow').value = d.col.slow;
            document.getElementById('cfgConfirm').value = d.col.conf;
            document.getElementById('enTof0').checked = d.col.en[0] === 1;
            document.getElementById('enTof1').checked = d.col.en[1] === 1;
            document.getElementById('enTof2').checked = d.col.en[2] === 1;
            document.getElementById('enBmpL').checked = d.col.en[3] === 1;
            document.getElementById('enBmpR').checked = d.col.en[4] === 1;
            document.getElementById('enTofHard').checked = d.col.en[5] === 1;

            document.getElementById('stratSel').value = d.ctrl.strat;
            document.getElementById('ctrlRevMs').value = d.ctrl.rev;
            document.getElementById('ctrlTurnMs').value = d.ctrl.trn;
            document.getElementById('ctrlCruise').value = d.ctrl.cSpd;
            document.getElementById('ctrlSlow').value = d.ctrl.sSpd;
            document.getElementById('ctrlRevSpd').value = d.ctrl.rSpd;
            document.getElementById('ctrlTrnSpd').value = d.ctrl.tSpd;

            document.getElementById('odDia').value = d.odom.dia;
            document.getElementById('odBase').value = d.odom.base;
            document.getElementById('odTicksL').value = d.odom.tL;
            document.getElementById('odTicksR').value = d.odom.tR;
            document.getElementById('odInvL').checked = d.odom.invL === 1;
            document.getElementById('odInvR').checked = d.odom.invR === 1;

            document.getElementById('mapW').value = d.map.w;
            document.getElementById('mapH').value = d.map.h;
            document.getElementById('mapCell').value = d.map.cell;
            document.getElementById('mapEn').checked = d.map.en === 1;

            updateTickCalc();
            cfgLoaded = true;
        }

        // System & FSM
        document.getElementById('fsm').innerText = d.fsm;
        document.getElementById('rssi').innerText = d.sys.rssi;
        document.getElementById('ram').innerText = d.sys.ram;
        document.getElementById('psram').innerText = d.sys.psram;
        document.getElementById('up').innerText = d.sys.up;
        document.getElementById('spd').innerText = Math.round(d.speed * 100) + '%';
        updateAutoBtn(d.auto === 1);

        // Statystyki mapy
        document.getElementById('mFree').innerText = d.map.free;
        document.getElementById('mOcc').innerText = d.map.occ;
        document.getElementById('mUnk').innerText = d.map.unk;
        document.getElementById('mMem').innerText = `${(d.map.mem / 1024).toFixed(1)} KB (${d.map.psram ? 'PSRAM' : 'RAM'})`;

        // Odometria
        document.getElementById('odomX').innerText = d.odom.x.toFixed(1);
        document.getElementById('odomY').innerText = d.odom.y.toFixed(1);
        document.getElementById('odomTh').innerText = d.odom.th.toFixed(1) + '°';
        document.getElementById('compassArrow').style.transform = `rotate(${-d.odom.th}deg)`;
        document.getElementById('odomDist').innerText = (d.odom.dist / 1000.0).toFixed(2) + ' m';
        document.getElementById('odomVel').innerText = `${Math.round(d.odom.vel)} mm/s | ${Math.round(d.odom.wVel)} °/s`;

        // ToF
        for(let i=0; i<3; i++) {
            document.getElementById('d'+i).innerText = d.dist[i] + ' mm';
            let okEl = document.getElementById('ok'+i);
            let isEn = d.col.en[i] === 1;
            okEl.innerText = !d.ok[i] ? 'OFFLINE' : (isEn ? 'ONLINE' : 'WYŁĄCZONY');
            okEl.className = (!d.ok[i] || !isEn) ? 'off' : '';

            let card = document.getElementById('card'+i);
            if (!isEn) card.style.borderColor = '#555';
            else if (d.dist[i] > 0 && d.dist[i] < d.col.hard) card.style.borderColor = '#ff1744';
            else if (d.dist[i] > 0 && d.dist[i] < d.col.slow) card.style.borderColor = '#ff9100';
            else card.style.borderColor = 'transparent';
        }

        // Zderzaki & Kolizje
        let bL = document.getElementById('bmpL');
        bL.innerText = d.col.bL ? 'UDERZENIE!' : (d.col.en[3] ? 'OK' : 'WYŁ');
        bL.style.color = d.col.bL ? '#ff1744' : (d.col.en[3] ? '#00e676' : '#888');

        let bR = document.getElementById('bmpR');
        bR.innerText = d.col.bR ? 'UDERZENIE!' : (d.col.en[4] ? 'OK' : 'WYŁ');
        bR.style.color = d.col.bR ? '#ff1744' : (d.col.en[4] ? '#00e676' : '#888');

        let cSide = document.getElementById('colSide');
        cSide.innerText = SIDE_NAMES[d.col.side] || 'BRAK';
        cSide.style.color = d.col.side > 0 ? '#ff1744' : '#00e676';

        let sBadge = document.getElementById('slowBadge');
        if (d.col.side > 0) { sBadge.innerText = 'HARD STOP'; sBadge.className = 'badge crit'; }
        else if (d.col.isSlow) { sBadge.innerText = 'SLOW ZONE'; sBadge.className = 'badge warn'; }
        else { sBadge.innerText = 'DROGA WOLNA'; sBadge.className = 'badge ok'; }

        // Silniki & Enkodery
        lastEncL = d.enc[0];
        lastEncR = d.enc[1];
        document.getElementById('encL').innerText = lastEncL;
        document.getElementById('encR').innerText = lastEncR;
        document.getElementById('mL_st').innerText = d.mot[0] ? (d.mot[1] ? 'TYŁ' : 'PRZÓD') : 'STOP';
        document.getElementById('mR_st').innerText = d.mot[2] ? (d.mot[3] ? 'PRZÓD' : 'TYŁ') : 'STOP';

        // Debug kontrolera: case'y, stany i statusy
        document.getElementById('dbgStrat').innerText = d.ctrl.stratName;
        document.getElementById('dbgAct').innerText = d.ctrl.actName;
        document.getElementById('dbgVBuf').innerText = d.ctrl.vBuf;
        document.getElementById('dbgWall').innerText = d.ctrl.wall ? 'TAK (1)' : 'NIE (0)';
        document.getElementById('dbgTurn').innerText = d.ctrl.tRight ? 'PRAWO' : 'LEWO';
        document.getElementById('dbgLatch').innerText = d.ctrl.mLatch ? 'TAK' : 'NIE';
        document.getElementById('dbgHit').innerText = SIDE_NAMES[d.ctrl.lastHit] || 'BRAK';

        document.querySelectorAll('#fsmPills .pill').forEach(p => {
            p.classList.toggle('active', p.dataset.s === d.fsm);
        });
        document.querySelectorAll('#actPills .pill').forEach(p => {
            let isCur = parseInt(p.dataset.a) === d.ctrl.act;
            p.classList.toggle('active-warn', isCur && d.ctrl.act > 0);
            p.classList.toggle('active', isCur && d.ctrl.act === 0);
        });
    }).catch(()=>{});
}

function pollLogs(force) {
    if (!force && document.getElementById('serPause').checked) return;
    fetch('/api/logs').then(r => r.text()).then(txt => {
        const box = document.getElementById('serialBox');
        if (box.textContent !== txt) {
            box.textContent = txt || '(brak logów)';
            if (document.getElementById('serAutoScroll').checked) {
                box.scrollTop = box.scrollHeight;
            }
        }
    }).catch(() => {});
}

function clearLogs() {
    fetch('/api/logs_clear').then(() => {
        document.getElementById('serialBox').textContent = '(wyczyszczono)';
    });
}

window.onload = function() {
    pollTelemetry();
    pollMap(true);
    pollLogs(true);
    setInterval(pollTelemetry, 200);
    setInterval(() => pollMap(false), 500);
    setInterval(() => pollLogs(false), 500);
    document.getElementById('mapEn').addEventListener('change', () => {
        let en = document.getElementById('mapEn').checked ? 1 : 0;
        fetch(`/api/map_cfg?en=${en}`)
            .then(() => document.getElementById('st').innerText = en ? 'Mapowanie WŁĄCZONE' : 'Mapowanie WSTRZYMANE');
    });
};

document.addEventListener('keydown', (e) => {
    if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
    if (e.repeat) return;
    const k = e.key.toLowerCase();
    if (k === 'w') cmd('fwd');
    else if (k === 's') cmd('back');
    else if (k === 'a') cmd('left');
    else if (k === 'd') cmd('right');
    else if (k === 'q') cmd('turn_left');
    else if (k === 'e') cmd('turn_right');
    else if (k === ' ') { e.preventDefault(); cmd('stop'); }
});

function toggleAuto() {
    let btn = document.getElementById('autoBtn');
    let willBeOn = !btn.innerText.includes('WŁ');
    fetch('/cmd?dir=' + (willBeOn ? 'auto_on' : 'auto_off')).then(r=>r.text()).then(t => {
        updateAutoBtn(willBeOn);
        document.getElementById('st').innerText = 'Tryb: ' + t;
    });
}

function cmd(c) {
    fetch('/cmd?dir=' + c).then(r => r.text()).then(t => {
        document.getElementById('st').innerText = 'Komenda: ' + t;
    });
}

function saveMapCfg() {
    let w  = document.getElementById('mapW').value;
    let h  = document.getElementById('mapH').value;
    let c  = document.getElementById('mapCell').value;
    let en = document.getElementById('mapEn').checked ? 1 : 0;
    fetch(`/api/map_cfg?w=${w}&h=${h}&cell=${c}&en=${en}`)
        .then(r => r.ok ? r.text() : Promise.reject())
        .then(() => { document.getElementById('st').innerText = `Zmieniono mapę na ${w}x${h} (${c} mm)`; pollMap(true); })
        .catch(() => document.getElementById('st').innerText = 'Błąd zmiany rozmiaru mapy!');
}

function clearMap() {
    fetch('/api/map_clear')
        .then(() => { document.getElementById('st').innerText = 'Wyczyszczono mapę'; pollMap(true); });
}

function exportMap(toCom) {
    let mode = document.getElementById('mapExpMode').value;
    if (toCom) {
        fetch(`/api/map_export?mode=${mode}&dst=com`)
            .then(r => r.ok ? r.text() : Promise.reject())
            .then(() => document.getElementById('st').innerText = `Wysłano mapę (${mode}) na port COM`)
            .catch(() => document.getElementById('st').innerText = 'Błąd eksportu na port COM!');
    } else {
        window.location.href = `/api/map_export?mode=${mode}`;
        document.getElementById('st').innerText = `Pobieranie pliku map_${mode}.txt...`;
    }
}

function mapNvs(op) {
    let mode = document.getElementById('mapExpMode').value;
    fetch(`/api/map_nvs?op=${op}&mode=${mode}`)
        .then(r => r.ok ? r.text() : r.text().then(t => Promise.reject(t)))
        .then(() => {
            document.getElementById('st').innerText = op === 'save' ? `Zapisano mapę (${mode}) w NVS` : `Wczytano mapę (${mode}) z NVS`;
            if (op === 'load') pollMap(true);
        })
        .catch(err => document.getElementById('st').innerText = 'Błąd NVS: ' + (err || 'niepowodzenie'));
}

function saveCfg(id) {
    let x = document.getElementById('x'+id).value;
    let y = document.getElementById('y'+id).value;
    let a = document.getElementById('a'+id).value;
    fetch(`/api/tof_cfg?id=${id}&x=${x}&y=${y}&a=${a}`)
        .then(() => document.getElementById('st').innerText = 'Zapisano pozycję ToF #' + id);
}

function saveColCfg() {
    let h  = document.getElementById('cfgHard').value;
    let s  = document.getElementById('cfgSlow').value;
    let c  = document.getElementById('cfgConfirm').value;
    let t0 = document.getElementById('enTof0').checked ? 1 : 0;
    let t1 = document.getElementById('enTof1').checked ? 1 : 0;
    let t2 = document.getElementById('enTof2').checked ? 1 : 0;
    let bL = document.getElementById('enBmpL').checked ? 1 : 0;
    let bR = document.getElementById('enBmpR').checked ? 1 : 0;
    let th = document.getElementById('enTofHard').checked ? 1 : 0;
    fetch(`/api/col_cfg?hard=${h}&slow=${s}&conf=${c}&t0=${t0}&t1=${t1}&t2=${t2}&bL=${bL}&bR=${bR}&th=${th}`)
        .then(() => document.getElementById('st').innerText = 'Zapisano ustawienia kolizji i czujników');
}

function saveCtrlCfg() {
    let st = document.getElementById('stratSel').value;
    let rv = document.getElementById('ctrlRevMs').value;
    let tr = document.getElementById('ctrlTurnMs').value;
    let cs = document.getElementById('ctrlCruise').value;
    let ss = document.getElementById('ctrlSlow').value;
    let rs = document.getElementById('ctrlRevSpd').value;
    let ts = document.getElementById('ctrlTrnSpd').value;
    fetch(`/api/ctrl_cfg?strat=${st}&rev=${rv}&trn=${tr}&cSpd=${cs}&sSpd=${ss}&rSpd=${rs}&tSpd=${ts}`)
        .then(() => document.getElementById('st').innerText = 'Zapisano strategię i prędkości manewrów');
}

function saveOdomCfg() {
    let d  = document.getElementById('odDia').value;
    let b  = document.getElementById('odBase').value;
    let tL = document.getElementById('odTicksL').value;
    let tR = document.getElementById('odTicksR').value;
    let iL = document.getElementById('odInvL').checked ? 1 : 0;
    let iR = document.getElementById('odInvR').checked ? 1 : 0;
    fetch(`/api/odom_cfg?dia=${d}&base=${b}&tL=${tL}&tR=${tR}&invL=${iL}&invR=${iR}`)
        .then(() => { updateTickCalc(); document.getElementById('st').innerText = 'Zapisano kalibrację odometrii'; });
}

function resetOdom() {
    fetch('/api/odom_reset')
        .then(() => document.getElementById('st').innerText = 'Zresetowano odometrię i enkodery do (0, 0, 0°)');
}
</script></body></html>
)rawliteral";

/* =========================================================================
 * HANDLERY HTTP
 * ========================================================================= */
static esp_err_t root_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t status_get_handler(httpd_req_t *req) {
    const char* resp = autoMode ? "on" : "off";
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t api_map_get_handler(httpd_req_t *req) {
    if (!spatialMap) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Map not initialized");
        return ESP_FAIL;
    }

    int w = spatialMap->getWidth();
    int h = spatialMap->getHeight();
    size_t gridBytes = (size_t)w * (size_t)h;
    size_t totalBytes = sizeof(MapBinaryHeader) + gridBytes;

    uint8_t* txBuf = static_cast<uint8_t*>(heap_caps_malloc(totalBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!txBuf) {
        txBuf = static_cast<uint8_t*>(heap_caps_malloc(totalBytes, MALLOC_CAP_8BIT));
    }
    if (!txBuf) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM exporting map");
        return ESP_FAIL;
    }

    RobotPose pose = odometry ? odometry->getPose() : RobotPose{};
    MapBinaryHeader hdr {
        .width          = (uint16_t)w,
        .height         = (uint16_t)h,
        .cellSize_mm    = spatialMap->getCellSizeMM(),
        .robotX_mm      = pose.x_mm,
        .robotY_mm      = pose.y_mm,
        .robotTheta_rad = pose.theta_rad,
    };

    std::memcpy(txBuf, &hdr, sizeof(MapBinaryHeader));
    spatialMap->exportStateGrid(txBuf + sizeof(MapBinaryHeader), gridBytes);

    httpd_resp_set_type(req, "application/octet-stream");
    esp_err_t err = httpd_resp_send(req, reinterpret_cast<const char*>(txBuf), totalBytes);
    heap_caps_free(txBuf);
    return err;
}

static esp_err_t api_map_cfg_handler(httpd_req_t *req) {
    char query[128], val[16];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK && spatialMap) {
        if (httpd_query_key_value(query, "en", val, sizeof(val)) == ESP_OK) {
            mappingEnabled = (atoi(val) != 0) ? 1 : 0;
        }

        int w = spatialMap->getWidth();
        int h = spatialMap->getHeight();
        float cell = spatialMap->getCellSizeMM();
        bool doResize = false;

        if (httpd_query_key_value(query, "w", val, sizeof(val)) == ESP_OK)    { w = atoi(val); doResize = true; }
        if (httpd_query_key_value(query, "h", val, sizeof(val)) == ESP_OK)    { h = atoi(val); doResize = true; }
        if (httpd_query_key_value(query, "cell", val, sizeof(val)) == ESP_OK) { cell = strtof(val, nullptr); doResize = true; }

        if (doResize) {
            if (w < 20) w = 20;
            if (w > 600) w = 600;
            if (h < 20) h = 20;
            if (h > 600) h = 600;
            if (cell < 10.0f) cell = 10.0f;
            if (cell > 500.0f) cell = 500.0f;

            if (!spatialMap->resize(w, h, cell)) {
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Resize failed");
                return ESP_FAIL;
            }
        }
        return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
    }
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid params");
    return ESP_FAIL;
}

static esp_err_t api_map_clear_handler(httpd_req_t *req) {
    if (spatialMap) spatialMap->clear();
    return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t api_map_export_handler(httpd_req_t *req) {
    if (!spatialMap) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Map not initialized");
        return ESP_FAIL;
    }

    MapExportMode mode = MAP_EXPORT_RAYS;
    bool toCom = false;
    char query[64], val[16];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "mode", val, sizeof(val)) == ESP_OK && strcmp(val, "grid") == 0) {
            mode = MAP_EXPORT_GRID;
        }
        if (httpd_query_key_value(query, "dst", val, sizeof(val)) == ESP_OK && strcmp(val, "com") == 0) {
            toCom = true;
        }
    }

    if (toCom) {
        bool ok = spatialMap->exportToSerial(mode);
        if (!ok) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "COM export failed");
            return ESP_FAIL;
        }
        return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
    }

    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition",
        (mode == MAP_EXPORT_RAYS) ? "attachment; filename=\"map_rays.txt\"" : "attachment; filename=\"map_grid.txt\"");

    auto httpChunkWriter = [](const char* data, size_t len, void* ctx) -> bool {
        return httpd_resp_send_chunk(static_cast<httpd_req_t*>(ctx), data, (ssize_t)len) == ESP_OK;
    };
    bool ok = spatialMap->exportTextStream(mode, httpChunkWriter, req);
    httpd_resp_send_chunk(req, nullptr, 0);
    return ok ? ESP_OK : ESP_FAIL;
}

static esp_err_t api_map_nvs_handler(httpd_req_t *req) {
    if (!spatialMap) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Map not initialized");
        return ESP_FAIL;
    }

    char query[64], op[16] = "", modeStr[16] = "rays";
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(query, "op", op, sizeof(op)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing op");
        return ESP_FAIL;
    }
    httpd_query_key_value(query, "mode", modeStr, sizeof(modeStr));
    MapExportMode mode = (strcmp(modeStr, "grid") == 0) ? MAP_EXPORT_GRID : MAP_EXPORT_RAYS;

    if (strcmp(op, "save") == 0) {
        if (!spatialMap->saveToNvs(mode)) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "NVS save failed (size limit?)");
            return ESP_FAIL;
        }
        return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
    }
    if (strcmp(op, "load") == 0) {
        if (!spatialMap->loadFromNvs(mode)) {
            httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "No saved map in NVS");
            return ESP_FAIL;
        }
        return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
    }
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid op");
    return ESP_FAIL;
}

static esp_err_t api_tof_get_handler(httpd_req_t *req) {
    static char buf[2048];
    uint16_t d[3] = {0, 0, 0};
    uint8_t ok[3] = {0, 0, 0};
    ToFSensorConfig c[3] = {};

    if (robot.tof) {
        for (int i = 0; i < 3; i++) {
            d[i]  = robot.tof->getDistanceMM(i);
            ok[i] = robot.tof->isOnline(i);
            c[i]  = robot.tof->getSensorConfig(i);
        }
    }

    long long encL = robot.motorLeft  ? (long long)robot.motorLeft->getSignedEncoderValue()  : 0;
    long long encR = robot.motorRight ? (long long)robot.motorRight->getSignedEncoderValue() : 0;

    uint8_t mL_on  = robot.motorLeft  ? robot.motorLeft->isOn()       : 0;
    uint8_t mL_dir = robot.motorLeft  ? robot.motorLeft->direction()  : 0;
    uint8_t mR_on  = robot.motorRight ? robot.motorRight->isOn()      : 0;
    uint8_t mR_dir = robot.motorRight ? robot.motorRight->direction() : 0;

    uint8_t bL = 0, bR = 0, cSide = 0, isSlow = 0;
    uint16_t hardMm = 70, slowMm = 220;
    uint32_t confMs = 120;
    uint8_t en[6] = {1, 1, 1, 1, 1, 1};
    if (collision) {
        bL     = collision->isLeftBumperHit() ? 1 : 0;
        bR     = collision->isRightBumperHit() ? 1 : 0;
        cSide  = static_cast<uint8_t>(collision->getCollisionSide());
        isSlow = collision->isSlowZone() ? 1 : 0;
        hardMm = collision->config.hardStopDist_mm;
        slowMm = collision->config.slowDownDist_mm;
        confMs = collision->config.tofConfirm_ms;
        en[0]  = collision->config.tofEnabled[0] ? 1 : 0;
        en[1]  = collision->config.tofEnabled[1] ? 1 : 0;
        en[2]  = collision->config.tofEnabled[2] ? 1 : 0;
        en[3]  = collision->config.bumperLeftEnabled ? 1 : 0;
        en[4]  = collision->config.bumperRightEnabled ? 1 : 0;
        en[5]  = collision->config.tofHardStopEnabled ? 1 : 0;
    }

    const char* fsmState  = controller ? controller->getActionName() : "N/A";
    uint8_t strat         = controller ? static_cast<uint8_t>(controller->strategy) : 0;
    const char* stratName = controller ? controller->getStrategyName() : "N/A";
    uint8_t actId         = controller ? controller->getMakingAction() : 0;
    const char* actName   = controller ? controller->getActionName() : "N/A";
    uint8_t foundWall     = controller ? controller->getFoundWall() : 0;
    long long vBuf        = controller ? (long long)controller->getValueBuffer() : 0;
    uint8_t tRight        = controller ? (controller->isTurnRightNext() ? 1 : 0) : 0;
    uint8_t mLatch        = controller ? (controller->isManualColLatched() ? 1 : 0) : 0;
    uint8_t lastHit       = controller ? static_cast<uint8_t>(controller->getLastHitSide()) : 0;
    uint32_t revMs        = controller ? controller->reverseDuration_ms : 350;
    uint32_t trnMs        = controller ? controller->turnDuration_ms : 450;
    double cSpd           = controller ? controller->cruiseSpeed  : 0.55;
    double sSpd           = controller ? controller->slowSpeed    : 0.35;
    double rSpd           = controller ? controller->reverseSpeed : 0.45;
    double tSpd           = controller ? controller->turnSpeed    : 0.45;

    RobotPose pose{};
    OdometryConfig oCfg{};
    float thDeg = 0.0f;
    if (odometry) {
        pose  = odometry->getPose();
        oCfg  = odometry->getConfig();
        thDeg = odometry->getThetaDeg();
    }

    SpatialMapStats mSt{};
    int mapW = 0, mapH = 0;
    float mapCell = 50.0f;
    if (spatialMap) {
        mSt     = spatialMap->getStats();
        mapW    = spatialMap->getWidth();
        mapH    = spatialMap->getHeight();
        mapCell = spatialMap->getCellSizeMM();
    }

    wifi_ap_record_t ap_info;
    int rssi = (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) ? ap_info.rssi : 0;
    uint32_t freeRamKb   = esp_get_free_heap_size() / 1024;
    uint32_t freePsramKb = heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024;
    uint32_t uptimeSec   = (uint32_t)(esp_timer_get_time() / 1000000ULL);

    snprintf(buf, sizeof(buf),
        "{\"auto\":%u,\"fsm\":\"%s\",\"speed\":%.2f,"
        "\"dist\":[%u,%u,%u],\"ok\":[%u,%u,%u],"
        "\"enc\":[%lld,%lld],\"mot\":[%u,%u,%u,%u],"
        "\"col\":{\"bL\":%u,\"bR\":%u,\"side\":%u,\"isSlow\":%u,\"hard\":%u,\"slow\":%u,\"conf\":%lu,\"en\":[%u,%u,%u,%u,%u,%u]},"
        "\"ctrl\":{\"strat\":%u,\"stratName\":\"%s\",\"act\":%u,\"actName\":\"%s\","
        "\"wall\":%u,\"vBuf\":%lld,\"tRight\":%u,\"mLatch\":%u,\"lastHit\":%u,"
        "\"rev\":%lu,\"trn\":%lu,\"cSpd\":%.2f,\"sSpd\":%.2f,\"rSpd\":%.2f,\"tSpd\":%.2f},"
        "\"odom\":{\"x\":%.1f,\"y\":%.1f,\"th\":%.1f,\"dist\":%.1f,\"vel\":%.1f,\"wVel\":%.1f,"
        "\"dia\":%.1f,\"base\":%.1f,\"tL\":%.1f,\"tR\":%.1f,\"invL\":%u,\"invR\":%u},"
        "\"map\":{\"w\":%d,\"h\":%d,\"cell\":%.1f,\"en\":%u,\"free\":%lu,\"occ\":%lu,\"unk\":%lu,\"mem\":%u,\"psram\":%u},"
        "\"sys\":{\"rssi\":%d,\"ram\":%lu,\"psram\":%lu,\"up\":%lu},"
        "\"cfg\":[{\"x\":%.1f,\"y\":%.1f,\"a\":%.1f},{\"x\":%.1f,\"y\":%.1f,\"a\":%.1f},{\"x\":%.1f,\"y\":%.1f,\"a\":%.1f}]}",
        autoMode, fsmState, robot.speed,
        d[0], d[1], d[2], ok[0], ok[1], ok[2],
        encL, encR, mL_on, mL_dir, mR_on, mR_dir,
        bL, bR, cSide, isSlow, hardMm, slowMm, (unsigned long)confMs,
        en[0], en[1], en[2], en[3], en[4], en[5],
        strat, stratName, actId, actName,
        foundWall, vBuf, tRight, mLatch, lastHit,
        (unsigned long)revMs, (unsigned long)trnMs, cSpd, sSpd, rSpd, tSpd,
        pose.x_mm, pose.y_mm, thDeg, pose.totalDist_mm, pose.linearVel_mms, pose.angularVel_degs,
        oCfg.wheelDiameter_mm, oCfg.wheelBase_mm, oCfg.ticksPerRevLeft, oCfg.ticksPerRevRight,
        oCfg.invertLeft ? 1 : 0, oCfg.invertRight ? 1 : 0,
        mapW, mapH, mapCell, mappingEnabled,
        (unsigned long)mSt.freeCells, (unsigned long)mSt.obstacleCells, (unsigned long)mSt.unexploredCells,
        (unsigned)mSt.memoryBytes, mSt.inPsram ? 1 : 0,
        rssi, (unsigned long)freeRamKb, (unsigned long)freePsramKb, (unsigned long)uptimeSec,
        c[0].offsetX_mm, c[0].offsetY_mm, c[0].angle_deg,
        c[1].offsetX_mm, c[1].offsetY_mm, c[1].angle_deg,
        c[2].offsetX_mm, c[2].offsetY_mm, c[2].angle_deg);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t api_tof_cfg_handler(httpd_req_t *req) {
    char query[128], val[32];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK && robot.tof) {
        int id = 0; float x = 0, y = 0, a = 0;
        if (httpd_query_key_value(query, "id", val, sizeof(val)) == ESP_OK) id = atoi(val);
        if (httpd_query_key_value(query, "x", val, sizeof(val)) == ESP_OK) x = strtof(val, nullptr);
        if (httpd_query_key_value(query, "y", val, sizeof(val)) == ESP_OK) y = strtof(val, nullptr);
        if (httpd_query_key_value(query, "a", val, sizeof(val)) == ESP_OK) a = strtof(val, nullptr);

        robot.tof->setSensorPosition(id, x, y, a);
        return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
    }
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid params");
    return ESP_FAIL;
}

static esp_err_t api_col_cfg_handler(httpd_req_t *req) {
    char query[160], val[16];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK && collision) {
        if (httpd_query_key_value(query, "hard", val, sizeof(val)) == ESP_OK) collision->config.hardStopDist_mm = (uint16_t)atoi(val);
        if (httpd_query_key_value(query, "slow", val, sizeof(val)) == ESP_OK) collision->config.slowDownDist_mm = (uint16_t)atoi(val);
        if (httpd_query_key_value(query, "conf", val, sizeof(val)) == ESP_OK) collision->config.tofConfirm_ms   = (uint32_t)atoi(val);
        if (httpd_query_key_value(query, "t0", val, sizeof(val)) == ESP_OK)   collision->config.tofEnabled[0]   = (atoi(val) != 0);
        if (httpd_query_key_value(query, "t1", val, sizeof(val)) == ESP_OK)   collision->config.tofEnabled[1]   = (atoi(val) != 0);
        if (httpd_query_key_value(query, "t2", val, sizeof(val)) == ESP_OK)   collision->config.tofEnabled[2]   = (atoi(val) != 0);
        if (httpd_query_key_value(query, "bL", val, sizeof(val)) == ESP_OK)   collision->config.bumperLeftEnabled  = (atoi(val) != 0);
        if (httpd_query_key_value(query, "bR", val, sizeof(val)) == ESP_OK)   collision->config.bumperRightEnabled = (atoi(val) != 0);
        if (httpd_query_key_value(query, "th", val, sizeof(val)) == ESP_OK)   collision->config.tofHardStopEnabled = (atoi(val) != 0);
        return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
    }
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid params");
    return ESP_FAIL;
}

static esp_err_t api_ctrl_cfg_handler(httpd_req_t *req) {
    char query[160], val[16];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK && controller) {
        if (httpd_query_key_value(query, "strat", val, sizeof(val)) == ESP_OK) {
            int s = atoi(val);
            if (s >= 0 && s <= 3) controller->strategy = static_cast<AvoidStrategy>(s);
        }
        if (httpd_query_key_value(query, "rev",  val, sizeof(val)) == ESP_OK) controller->reverseDuration_ms = (uint32_t)atoi(val);
        if (httpd_query_key_value(query, "trn",  val, sizeof(val)) == ESP_OK) controller->turnDuration_ms    = (uint32_t)atoi(val);
        if (httpd_query_key_value(query, "cSpd", val, sizeof(val)) == ESP_OK) controller->cruiseSpeed        = strtod(val, nullptr);
        if (httpd_query_key_value(query, "sSpd", val, sizeof(val)) == ESP_OK) controller->slowSpeed          = strtod(val, nullptr);
        if (httpd_query_key_value(query, "rSpd", val, sizeof(val)) == ESP_OK) controller->reverseSpeed       = strtod(val, nullptr);
        if (httpd_query_key_value(query, "tSpd", val, sizeof(val)) == ESP_OK) controller->turnSpeed          = strtod(val, nullptr);
        return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
    }
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid params");
    return ESP_FAIL;
}

static esp_err_t api_odom_cfg_handler(httpd_req_t *req) {
    char query[160], val[16];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK && odometry) {
        OdometryConfig cfg = odometry->getConfig();
        if (httpd_query_key_value(query, "dia",  val, sizeof(val)) == ESP_OK) cfg.wheelDiameter_mm = strtof(val, nullptr);
        if (httpd_query_key_value(query, "base", val, sizeof(val)) == ESP_OK) cfg.wheelBase_mm     = strtof(val, nullptr);
        if (httpd_query_key_value(query, "tL",   val, sizeof(val)) == ESP_OK) cfg.ticksPerRevLeft  = strtof(val, nullptr);
        if (httpd_query_key_value(query, "tR",   val, sizeof(val)) == ESP_OK) cfg.ticksPerRevRight = strtof(val, nullptr);
        if (httpd_query_key_value(query, "invL", val, sizeof(val)) == ESP_OK) cfg.invertLeft       = (atoi(val) != 0);
        if (httpd_query_key_value(query, "invR", val, sizeof(val)) == ESP_OK) cfg.invertRight      = (atoi(val) != 0);
        odometry->setConfig(cfg);
        return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
    }
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid params");
    return ESP_FAIL;
}

static esp_err_t api_odom_reset_handler(httpd_req_t *req) {
    if (odometry) odometry->reset(true);
    return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t api_logs_get_handler(httpd_req_t *req) {
    static char outBuf[LOG_BUF_SIZE + 1];
    size_t len = 0;

    portENTER_CRITICAL(&s_logMux);
    len = s_logCount;
    size_t start = (s_logHead + LOG_BUF_SIZE - s_logCount) % LOG_BUF_SIZE;
    for (size_t i = 0; i < len; i++) {
        outBuf[i] = s_logBuf[(start + i) % LOG_BUF_SIZE];
    }
    outBuf[len] = '\0';
    portEXIT_CRITICAL(&s_logMux);

    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_send(req, outBuf, len);
}

static esp_err_t api_logs_clear_handler(httpd_req_t *req) {
    portENTER_CRITICAL(&s_logMux);
    s_logHead = 0;
    s_logCount = 0;
    portEXIT_CRITICAL(&s_logMux);
    return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t cmd_get_handler(httpd_req_t *req) {
    char query[64];
    char dir[20];

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "dir", dir, sizeof(dir)) == ESP_OK) {
            ESP_LOGI(TAG, "Received command from web: %s", dir);

            if (strcmp(dir, "auto_on") == 0) {
                autoMode = 1;
            } else if (strcmp(dir, "auto_off") == 0) {
                autoMode = 0;
                robot.stop();
            } else if (!autoMode) {
                if (strcmp(dir, "fwd") == 0)             { robot.uploadSpeed(); robot.forward(); robot.start(); }
                else if (strcmp(dir, "back") == 0)       { robot.uploadSpeed(); robot.backward(); robot.start(); }
                else if (strcmp(dir, "left") == 0)       { robot.uploadSpeed(); robot.rotateLeft(); robot.start(); }
                else if (strcmp(dir, "right") == 0)      { robot.uploadSpeed(); robot.rotateRight(); robot.start(); }
                else if (strcmp(dir, "turn_left") == 0)  { robot.uploadSpeed(); robot.turnLeft(); }
                else if (strcmp(dir, "turn_right") == 0) { robot.uploadSpeed(); robot.turnRight(); }
                else if (strcmp(dir, "stop") == 0)       { robot.stop(); }
                else if (strcmp(dir, "speedup") == 0) {
                    robot.speed += 0.1;
                    if (robot.speed > 1.0) robot.speed = 1.0;
                    robot.uploadSpeed();
                } else if (strcmp(dir, "speeddown") == 0) {
                    robot.speed -= 0.1;
                    if (robot.speed < 0.0) robot.speed = 0.0;
                    robot.uploadSpeed();
                }
            }
            return httpd_resp_send(req, dir, HTTPD_RESP_USE_STRLEN);
        }
    }
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No dir parameter.");
    return ESP_FAIL;
}

void WebServer::start() {
    if (!s_origVprintf) {
        s_origVprintf = esp_log_set_vprintf(webLogVprintfHook);
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 18;
    config.stack_size       = 8192;
    httpd_handle_t server = nullptr;

    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t uris[] = {
            { .uri = "/",               .method = HTTP_GET, .handler = root_get_handler,       .user_ctx = nullptr },
            { .uri = "/status",         .method = HTTP_GET, .handler = status_get_handler,     .user_ctx = nullptr },
            { .uri = "/cmd",            .method = HTTP_GET, .handler = cmd_get_handler,        .user_ctx = nullptr },
            { .uri = "/api/tof",        .method = HTTP_GET, .handler = api_tof_get_handler,    .user_ctx = nullptr },
            { .uri = "/api/tof_cfg",    .method = HTTP_GET, .handler = api_tof_cfg_handler,    .user_ctx = nullptr },
            { .uri = "/api/col_cfg",    .method = HTTP_GET, .handler = api_col_cfg_handler,    .user_ctx = nullptr },
            { .uri = "/api/ctrl_cfg",   .method = HTTP_GET, .handler = api_ctrl_cfg_handler,   .user_ctx = nullptr },
            { .uri = "/api/odom_cfg",   .method = HTTP_GET, .handler = api_odom_cfg_handler,   .user_ctx = nullptr },
            { .uri = "/api/odom_reset", .method = HTTP_GET, .handler = api_odom_reset_handler, .user_ctx = nullptr },
            { .uri = "/api/map",        .method = HTTP_GET, .handler = api_map_get_handler,    .user_ctx = nullptr },
            { .uri = "/api/map_cfg",    .method = HTTP_GET, .handler = api_map_cfg_handler,    .user_ctx = nullptr },
            { .uri = "/api/map_clear",  .method = HTTP_GET, .handler = api_map_clear_handler,  .user_ctx = nullptr },
            { .uri = "/api/map_export", .method = HTTP_GET, .handler = api_map_export_handler, .user_ctx = nullptr },
            { .uri = "/api/map_nvs",    .method = HTTP_GET, .handler = api_map_nvs_handler,    .user_ctx = nullptr },
            { .uri = "/api/logs",       .method = HTTP_GET, .handler = api_logs_get_handler,   .user_ctx = nullptr },
            { .uri = "/api/logs_clear", .method = HTTP_GET, .handler = api_logs_clear_handler, .user_ctx = nullptr },
        };
        for (const auto &u : uris) {
            httpd_register_uri_handler(server, &u);
        }
        ESP_LOGI(TAG, "HTTP server started with %d handlers", (int)(sizeof(uris)/sizeof(uris[0])));
    }
}