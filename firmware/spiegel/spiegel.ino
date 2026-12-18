// Leuchtspiegel 40 x 160 x 5 cm – Licht folgt der Hand
// ESP32 + 1012 LEDs WS2812B (11 Bahnen x 92, 60 LEDs/m) + 2 Tiefensensoren VL53L5CX (oben + unten)
// Bibliotheken: FastLED, SparkFun VL53L5CX Arduino Library

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <FastLED.h>
#include <SparkFun_VL53L5CX_Library.h>

// ======== EINSTELLUNGEN (nur hier etwas ändern) ========
#define LED_PIN    16         // Datenkabel der LEDs
#define COLS       11         // senkrechte LED-Bahnen
#define PER_COL    92         // LEDs pro Bahn
#define MAX_MA     5500       // Stromlimit in mA (Netzteil 6 A)
#define LPN_PIN    26         // LPn-Kabel vom UNTEREN Sensor

const float COL_PITCH    = 36.55;  // mm zwischen zwei Bahnen
const float LED_PITCH    = 16.67;  // mm zwischen zwei LEDs (60 LEDs/m)
const float SENSOR_GAP   = 70.0;   // mm vom Sensor bis zur ersten/letzten LED einer Bahn (nachmessen!)
const float SENSOR_OUT   = 15.0;   // mm, wie weit die Sensoren vor der Spiegelfläche sitzen
const float TILT_DEG     = 25.0;   // Neigung der Sensoren weg vom Spiegel
const float NEAR_MM      = 20.0;   // Hand so nah = volle Helligkeit

bool FLIP_X_BOTTOM = false, FLIP_Y_BOTTOM = false;  // Licht seitenverkehrt? -> true
bool FLIP_X_TOP    = false, FLIP_Y_TOP    = false;

const char* AP_NAME = "Spiegel";
const char* AP_PASS = "spiegel123";   // BITTE ÄNDERN (mind. 8 Zeichen)
// =======================================================

#define NUM_LEDS (COLS * PER_COL)
const float FOV_DEG = 45.0;
const float H = (PER_COL - 1) * LED_PITCH;   // Höhe der LED-Fläche in mm

float FAR_MM = 250.0;    // in der App einstellbar
float SPREAD_MM = 70.0;  // in der App einstellbar

CRGB leds[NUM_LEDS];
float level[NUM_LEDS], target[NUM_LEDS];

WebServer server(80);
Preferences prefs;
uint8_t colR = 0, colG = 140, colB = 255, maxBright = 230, idleGlow = 0;
bool powerOn = true;   // Ein/Aus über die App

// Finger auf dem Handy-Spiegel
struct TouchPt { float x, y; };
TouchPt touches[5];
int touchCount = 0;
uint32_t touchTime = 0;

struct Hit { float x, y, c; };
Hit hits[128];
int hitCount = 0;

struct Eye {
  SparkFun_VL53L5CX dev;
  VL53L5CX_ResultsData data;
  bool ok = false;
  bool top;             // true = oben, schaut nach unten
  bool flipX, flipY;
  uint16_t baseline[64];
  int calFrames = 0;
  Hit buf[64];
  int n = 0;
};
Eye eyeBottom, eyeTop;
const int CAL_NEEDED = 40;

int ledIndex(int c, int k) {          // k = LED von unten gezählt
  return c * PER_COL + ((c % 2 == 0) ? k : PER_COL - 1 - k);
}
float ledX(int c) { return (c - (COLS - 1) / 2.0f) * COL_PITCH; }
float ledY(int k) { return k * LED_PITCH; }

void startCalibration() {
  for (Eye* e : { &eyeBottom, &eyeTop }) {
    for (int i = 0; i < 64; i++) e->baseline[i] = 4000;
    e->calFrames = 0; e->n = 0;
  }
}
bool calibrating() {
  return (eyeBottom.ok && eyeBottom.calFrames < CAL_NEEDED) || (eyeTop.ok && eyeTop.calFrames < CAL_NEEDED);
}

void readEye(Eye& e) {
  if (!powerOn) { e.n = 0; return; }
  if (!e.ok || !e.dev.isDataReady()) return;
  if (!e.dev.getRangingData(&e.data)) return;
  const float t = TILT_DEG * DEG_TO_RAD;
  const float s = e.top ? -1 : 1;        // oben schaut nach unten
  const float fy = s * cosf(t), fz = sinf(t);
  const float uy = -s * sinf(t), uz = cosf(t);
  const float sy = e.top ? H + SENSOR_GAP : -SENSOR_GAP;
  e.n = 0;
  for (int k = 0; k < 64; k++) {
    int row = k / 8, col = k % 8;
    if (e.flipX) col = 7 - col;
    if (e.flipY) row = 7 - row;
    uint16_t d = e.data.distance_mm[k];
    uint8_t st = e.data.target_status[k];
    bool valid = (st == 5 || st == 9) && d > 0;
    if (e.calFrames < CAL_NEEDED) { if (valid && d < e.baseline[k]) e.baseline[k] = d; continue; }
    if (!valid || d > (int)e.baseline[k] - 50) continue;
    float ah = ((col - 3.5f) / 8.0f) * FOV_DEG * DEG_TO_RAD;
    float av = ((row - 3.5f) / 8.0f) * FOV_DEG * DEG_TO_RAD;
    float dx = s * tanf(ah), dy = fy + tanf(av) * uy, dz = fz + tanf(av) * uz;
    float nrm = sqrtf(dx * dx + dy * dy + dz * dz);
    float px = d * dx / nrm, py = sy + d * dy / nrm, pz = d * dz / nrm + SENSOR_OUT;
    if (pz < 0) pz = 0;
    float c = (FAR_MM - pz) / (FAR_MM - NEAR_MM);
    if (c <= 0) continue;
    e.buf[e.n++] = { px, py, c > 1 ? 1 : c };
  }
  if (e.calFrames < CAL_NEEDED) e.calFrames++;
}

void computeTargets() {
  hitCount = 0;
  for (Eye* e : { &eyeBottom, &eyeTop }) for (int i = 0; i < e->n; i++) hits[hitCount++] = e->buf[i];
  if (millis() - touchTime < 400) {                 // Finger auf dem Handy = volle Helligkeit
    const float W = (COLS - 1) * COL_PITCH;
    for (int i = 0; i < touchCount && hitCount < 128; i++)
      hits[hitCount++] = { (touches[i].x - 0.5f) * W, (1.0f - touches[i].y) * H, 1.0f };
  }
  for (int c = 0; c < COLS; c++) {
    for (int k = 0; k < PER_COL; k++) {
      float lx = ledX(c), ly = ledY(k), best = 0;
      for (int h = 0; h < hitCount; h++) {
        float sp = SPREAD_MM * (0.6f + 0.8f * hits[h].c);
        float dx = lx - hits[h].x, dy = ly - hits[h].y;
        if (fabsf(dx) > 3 * sp || fabsf(dy) > 3 * sp) continue;   // weit weg: überspringen
        float v = hits[h].c * expf(-(dx * dx + dy * dy) / (2 * sp * sp));
        if (v > best) best = v;
      }
      target[ledIndex(c, k)] = best;
    }
  }
}

void drawLeds() {
  if (!powerOn) { FastLED.clear(); FastLED.show(); return; }
  bool cal = calibrating();
  for (int i = 0; i < NUM_LEDS; i++) {
    float t = cal ? 0 : target[i];
    level[i] += (t - level[i]) * (t > level[i] ? 0.35f : 0.05f);
    float b = idleGlow / 255.0f + level[i] * (1.0f - idleGlow / 255.0f);
    leds[i] = CRGB(colR, colG, colB);
    leds[i].nscale8_video((uint8_t)(b * maxBright));
  }
  // Status-LED unten links: blinkt weiss = kalibriert, rot = Sensor fehlt
  if (!eyeBottom.ok || !eyeTop.ok) leds[ledIndex(0, 0)] = (millis() / 400) % 2 ? CRGB(40, 0, 0) : CRGB::Black;
  else if (cal) leds[ledIndex(0, 0)] = (millis() / 250) % 2 ? CRGB(25, 25, 25) : CRGB::Black;
  FastLED.show();
}

// ---------- Handy-App ----------
String hex2(uint8_t v) { char b[3]; sprintf(b, "%02x", v); return String(b); }

void handleRoot() {
  String col = "#" + hex2(colR) + hex2(colG) + hex2(colB);
  String h = F("<!DOCTYPE html><html><head><meta name=viewport content='width=device-width,initial-scale=1'>"
    "<meta name=apple-mobile-web-app-capable content=yes><meta name=mobile-web-app-capable content=yes>"
    "<meta name=apple-mobile-web-app-title content=Spiegel><meta name=theme-color content=#111>"
    "<title>Spiegel</title><style>body{font-family:sans-serif;max-width:420px;margin:30px auto;padding:0 16px;background:#111;color:#eee}"
    "label{display:flex;justify-content:space-between;margin:22px 0 8px;font-weight:bold}label span{font-weight:normal;color:#aaa}"
    "input[type=range]{width:100%}input[type=color]{width:100%;height:70px;border:0;background:none}"
    "button{width:100%;padding:14px;margin-top:26px;font-size:17px;border:0;border-radius:8px;background:#eee;color:#111}</style></head><body>"
    "<h1>Spiegel</h1><button id=p style='margin-top:0'></button><label>Farbe</label><input type=color id=c value='");
  h += col;
  h += F("'><label>Spiegel am Handy <span>mit dem Finger drüberfahren</span></label>"
    "<canvas id=m width=100 height=400 style='display:block;margin:0 auto;height:55vh;aspect-ratio:1/4;"
    "background:linear-gradient(135deg,#cfd6de,#eef2f5 50%,#aab3bd);border-radius:4px;touch-action:none'></canvas>"
    "<label>Max. Helligkeit</label><input type=range id=b min=20 max=255 value='");
  h += String(maxBright);
  h += F("'><label>Grundleuchten <span>ohne Hand</span></label><input type=range id=g min=0 max=60 value='");
  h += String(idleGlow);
  h += F("'><label>Reagiert ab <span id=dv></span></label><input type=range id=d min=60 max=600 step=10 value='");
  h += String((int)FAR_MM);
  h += F("'><label>Grösse des Lichts <span id=sv></span></label><input type=range id=s min=30 max=150 value='");
  h += String((int)SPREAD_MM);
  h += F("'><button id=k>Neu kalibrieren (3 s Abstand halten)</button>"
    "<script>const u=()=>{dv.textContent=Math.round(d.value/10)+' cm';sv.textContent=s.value<60?'klein':s.value<100?'mittel':'gross'};"
    "const send=()=>{u();fetch('/set?c='+encodeURIComponent(c.value)+'&b='+b.value+'&g='+g.value+'&d='+d.value+'&s='+s.value)};"
    "c.oninput=send;for(const e of[b,g,d,s]){e.onchange=send;e.oninput=u}u();k.onclick=()=>fetch('/cal');"
    "let on=");
  h += powerOn ? "true" : "false";
  h += F(";const sp=()=>{p.textContent=on?'Ausschalten':'Einschalten';p.style.background=on?'#eee':'#36a2ff'};sp();"
    "p.onclick=()=>{on=!on;sp();fetch('/power?on='+(on?1:0))};"
    "const x2=m.getContext('2d'),P=new Map();let pts=[],busy=0,last=0;"
    "const draw=()=>{x2.clearRect(0,0,100,400);for(const q of pts){const g=x2.createRadialGradient(q[0]*100,q[1]*400,0,q[0]*100,q[1]*400,45);"
    "g.addColorStop(0,c.value);g.addColorStop(1,'rgba(0,0,0,0)');x2.fillStyle=g;x2.fillRect(0,0,100,400)}};"
    "const tx=f=>{const n=Date.now();if(!f&&(busy||n-last<60))return;busy=1;last=n;"
    "fetch('/touch?t='+pts.map(q=>q[0].toFixed(3)+','+q[1].toFixed(3)).join(';')).finally(()=>busy=0)};"
    "const ev=e=>{e.preventDefault();const r=m.getBoundingClientRect(),t=e.type;"
    "if(t=='pointerdown')m.setPointerCapture(e.pointerId);"
    "if(t=='pointerup'||t=='pointercancel')P.delete(e.pointerId);"
    "else if(t=='pointerdown'||P.has(e.pointerId))P.set(e.pointerId,[Math.min(1,Math.max(0,(e.clientX-r.left)/r.width)),Math.min(1,Math.max(0,(e.clientY-r.top)/r.height))]);"
    "pts=[...P.values()];draw();tx(t!='pointermove')};"
    "for(const t of['pointerdown','pointermove','pointerup','pointercancel'])m.addEventListener(t,ev);"
    "setInterval(()=>{if(pts.length)tx(0)},150);</script></body></html>");
  server.send(200, "text/html", h);
}

void handleSet() {
  if (server.hasArg("c")) { long v = strtol(server.arg("c").c_str() + 1, NULL, 16); colR = (v >> 16) & 255; colG = (v >> 8) & 255; colB = v & 255; }
  if (server.hasArg("b")) maxBright = constrain(server.arg("b").toInt(), 20, 255);
  if (server.hasArg("g")) idleGlow = constrain(server.arg("g").toInt(), 0, 60);
  if (server.hasArg("d")) FAR_MM = constrain(server.arg("d").toInt(), 60, 600);
  if (server.hasArg("s")) SPREAD_MM = constrain(server.arg("s").toInt(), 30, 150);
  prefs.putUChar("r", colR); prefs.putUChar("g", colG); prefs.putUChar("bl", colB);
  prefs.putUChar("mb", maxBright); prefs.putUChar("ig", idleGlow);
  prefs.putFloat("far", FAR_MM); prefs.putFloat("sp", SPREAD_MM);
  server.send(200, "text/plain", "ok");
}
void handleCal() { startCalibration(); server.send(200, "text/plain", "ok"); }

void handleTouch() {                     // t=x,y;x,y  (0..1, oben links = 0,0)
  String t = server.arg("t");
  touchCount = 0;
  int start = 0;
  while (start < (int)t.length() && touchCount < 5) {
    int end = t.indexOf(';', start); if (end < 0) end = t.length();
    int comma = t.indexOf(',', start);
    if (comma > start && comma < end) {
      touches[touchCount].x = t.substring(start, comma).toFloat();
      touches[touchCount].y = t.substring(comma + 1, end).toFloat();
      touchCount++;
    }
    start = end + 1;
  }
  touchTime = touchCount ? millis() : 0;
  server.send(200, "text/plain", "ok");
}

void handlePower() {
  bool want = server.arg("on") == "1";
  if (want != powerOn) {
    powerOn = want;
    for (Eye* e : { &eyeBottom, &eyeTop }) {
      if (!e->ok) continue;
      if (powerOn) e->dev.startRanging(); else e->dev.stopRanging();   // Sensoren schlafen lassen
    }
    if (powerOn) startCalibration();
    for (int i = 0; i < NUM_LEDS; i++) level[i] = 0;
    prefs.putBool("on", powerOn);
  }
  server.send(200, "text/plain", "ok");
}

bool startEye(Eye& e, bool doBegin) {
  if (doBegin && !e.dev.begin()) return false;
  e.dev.setResolution(64);
  e.dev.setRangingFrequency(15);
  e.dev.startRanging();
  return true;
}

void setup() {
  Serial.begin(115200);
  FastLED.addLeds<WS2812B, LED_PIN, GRB>(leds, NUM_LEDS);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, MAX_MA);
  FastLED.clear(true);

  prefs.begin("spiegel", false);
  colR = prefs.getUChar("r", colR); colG = prefs.getUChar("g", colG); colB = prefs.getUChar("bl", colB);
  maxBright = prefs.getUChar("mb", maxBright); idleGlow = prefs.getUChar("ig", idleGlow);
  FAR_MM = prefs.getFloat("far", FAR_MM); SPREAD_MM = prefs.getFloat("sp", SPREAD_MM);
  powerOn = prefs.getBool("on", true);

  WiFi.softAP(AP_NAME, AP_PASS);
  server.on("/", handleRoot); server.on("/set", handleSet); server.on("/cal", handleCal); server.on("/power", handlePower); server.on("/touch", handleTouch);
  server.begin();

  eyeBottom.top = false; eyeBottom.flipX = FLIP_X_BOTTOM; eyeBottom.flipY = FLIP_Y_BOTTOM;
  eyeTop.top = true;     eyeTop.flipX = FLIP_X_TOP;       eyeTop.flipY = FLIP_Y_TOP;

  Wire.begin(21, 22);
  Wire.setClock(100000);                 // langsam = sicher bei langen Kabeln

  // Beide Sensoren haben dieselbe Adresse. Unteren kurz ausschalten,
  // oberen starten und auf neue Adresse 0x44 umstellen.
  pinMode(LPN_PIN, OUTPUT);
  digitalWrite(LPN_PIN, LOW);
  delay(100);
  Serial.println("Oberer Sensor startet (ca. 10 s)...");
  if (eyeTop.dev.begin()) {
    eyeTop.dev.setAddress(0x44);
    eyeTop.ok = startEye(eyeTop, false);
  }
  digitalWrite(LPN_PIN, HIGH);
  delay(100);
  Serial.println("Unterer Sensor startet (ca. 10 s)...");
  eyeBottom.ok = startEye(eyeBottom, true);
  Serial.printf("Oben: %s, unten: %s\n", eyeTop.ok ? "ok" : "FEHLT", eyeBottom.ok ? "ok" : "FEHLT");
  if (!powerOn) { if (eyeTop.ok) eyeTop.dev.stopRanging(); if (eyeBottom.ok) eyeBottom.dev.stopRanging(); }
  startCalibration();
}

void loop() {
  server.handleClient();
  readEye(eyeBottom);
  readEye(eyeTop);
  static uint32_t last = 0;
  if (millis() - last >= 16) { last = millis(); computeTargets(); drawLeds(); }
}
