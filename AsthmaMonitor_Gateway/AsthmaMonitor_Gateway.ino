/***************************************************************************
  CONNECTED ASTHMA ENVIRONMENT MONITOR
  Board 2 - Gateway (LoRa RECEIVER + Wi-Fi web dashboard)
  Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262)

  Group: Ghalia MESTIRI, Lily CAO, Eitan MELIHAN-CHEININ - MDS2

  What this board does:
    1. Listens continuously on LoRa (interrupt on DIO1 when a frame arrives)
    2. Checks the frame (size, magic byte, version), decodes the 20-byte payload
    3. Counts received / lost frames using the sequence number, stores RSSI/SNR
    4. Keeps a short history (last 120 frames) for the chart
    5. Connects to Wi-Fi (or creates its own access point if it can't) and
       serves a live dashboard:
          /          -> HTML page (no internet needed, everything is embedded)
          /api/data  -> JSON with the latest values + history (polled every 2 s)
    6. Shows IP address, link quality and current status on the built-in OLED

  Libraries (Arduino Library Manager):
    - RadioLib (works with v7.x and v8.x)
    - Adafruit SSD1306 (+ Adafruit GFX Library)
    - WiFi, WebServer, ESPmDNS are included with the ESP32 core
****************************************************************************/

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <RadioLib.h>

// =========================================================================
// ============================ USER SETTINGS ==============================
// =========================================================================

// Wi-Fi network to join (a phone hotspot works well for the demo).
// Note: eduroam / WPA2-Enterprise networks are NOT supported by this code.
const char* WIFI_SSID     = "TelephoneGhalia";
const char* WIFI_PASSWORD = "passe123";
const unsigned long WIFI_TIMEOUT_MS = 15000;

// If the Wi-Fi above is unreachable, the board creates its own network:
// connect to it and open http://192.168.4.1
const char* AP_SSID     = "AsthmaMonitor";
const char* AP_PASSWORD = "asthma2026";     // at least 8 characters

// Dashboard also reachable at http://asthma.local (Mac/iPhone/Windows 10+)
const char* MDNS_NAME = "asthma";

// No frame for this long -> "LoRa link lost" (sender sends every 10 s, or 3 s in demo mode)
const unsigned long LINK_LOST_MS = 35000;

// -------------------- Heltec V3 internal pins (do not change) ------------
const int OLED_SDA = 17;
const int OLED_SCL = 18;
const int OLED_RST = 21;
const int VEXT_CTRL_PIN = 36;   // LOW = Vext ON (powers the OLED)

const int LORA_NSS  = 8;
const int LORA_SCK  = 9;
const int LORA_MOSI = 10;
const int LORA_MISO = 11;
const int LORA_RST  = 12;
const int LORA_BUSY = 13;
const int LORA_DIO1 = 14;

// ------------------- LoRa settings (MUST match Board 1) ------------------
const uint32_t LORA_FREQ_HZ    = 869525000UL;
const uint32_t LORA_BW_HZ      = 125000UL;
const uint8_t  LORA_SF         = 7;
const uint8_t  LORA_CR         = 5;
const uint8_t  LORA_SYNC_WORD  = 0x12;
const int8_t   LORA_TX_POWER   = 14;
const uint16_t LORA_PREAMBLE   = 8;

// =========================================================================
// ============== LoRa FRAME (MUST be identical to Board 1) ================
// =========================================================================

#define PACKET_MAGIC   0xA5
#define PACKET_VERSION 1
#define FLAG_FLAP_OPEN  0x01
#define FLAG_OVERRIDE   0x02
#define FLAG_DEMO       0x04
#define FLAG_FORCED     0x08
#define FLAG_SENSOR_ERR 0x10

struct __attribute__((packed)) TelemetryPacket {
  uint8_t  magic;
  uint8_t  version;
  uint16_t seq;
  int16_t  temp_x100;
  uint16_t hum_x100;
  uint16_t gas_x10;
  uint8_t  gasRatioPct;
  uint16_t risk_x10;
  uint16_t instRisk_x10;
  uint8_t  tScore;
  uint8_t  hScore;
  uint8_t  gScore;
  uint8_t  level;         // 0 NORMAL, 1 WARNING, 2 ALERT, 3 CALIBRATING
  uint8_t  flags;
};
static_assert(sizeof(TelemetryPacket) == 20, "TelemetryPacket must be 20 bytes");

const char* LEVEL_NAMES[] = { "NORMAL", "WARNING", "ALERT", "CALIBRATING" };

// =========================================================================
// ============================ OBJECTS / STATE ============================
// =========================================================================

Adafruit_SSD1306 display(128, 64, &Wire1, OLED_RST);
SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
WebServer server(80);

bool oledOk = false;
bool radioOk = false;
bool apMode = false;
String ipAddress = "-";

volatile bool rxFlag = false;      // set by the LoRa interrupt

TelemetryPacket last;              // latest valid frame
bool hasData = false;
unsigned long lastRxMillis = 0;
float lastRssi = 0, lastSnr = 0;
uint32_t rxCount = 0, lostCount = 0, badCount = 0;
uint16_t lastSeq = 0;

// History for the chart
const int HISTORY_SIZE = 120;
struct HistoryPoint {
  unsigned long t;     // millis() at reception
  float risk;
  float hum;
  float temp;
  uint8_t gasPct;
};
HistoryPoint history[HISTORY_SIZE];
int historyHead = 0;     // next write position
int historyCount = 0;

unsigned long lastOled = 0;

// =========================================================================
// ============================ DASHBOARD PAGE =============================
// =========================================================================

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Asthma Environment Monitor</title>
<style>
  :root{
    --bg:#f4f6f8; --card:#ffffff; --ink:#1d2530; --muted:#6b7480; --line:#e3e7ec;
    --ok:#1f9d55; --warn:#e08a00; --alert:#d64545; --calib:#6b7280;
  }
  *{box-sizing:border-box}
  body{margin:0;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,Helvetica,Arial,sans-serif;
       background:var(--bg);color:var(--ink)}
  .wrap{max-width:960px;margin:0 auto;padding:20px 16px 40px}
  header{display:flex;flex-wrap:wrap;align-items:baseline;justify-content:space-between;gap:8px;margin-bottom:16px}
  h1{font-size:22px;margin:0}
  .sub{color:var(--muted);font-size:13px}
  .badges span{display:inline-block;font-size:11px;font-weight:700;letter-spacing:.04em;padding:3px 8px;
       border-radius:99px;margin-left:6px;background:#e8ebef;color:#3b4552}
  .badges .sim{background:#fde7c4;color:#8a5200}
  .badges .lost{background:#fbd5d5;color:#9b1c1c}
  .status{border-radius:14px;padding:20px 22px;color:#fff;display:flex;justify-content:space-between;
       align-items:center;gap:16px;flex-wrap:wrap;background:var(--calib);transition:background .4s}
  .status .lvl{font-size:30px;font-weight:800;letter-spacing:.03em}
  .status .desc{font-size:14px;opacity:.92;margin-top:4px;max-width:520px}
  .status .score{text-align:right}
  .status .score b{font-size:40px;display:block;line-height:1}
  .status .score small{opacity:.85}
  .bar{position:relative;height:12px;border-radius:99px;margin:14px 2px 4px;
       background:linear-gradient(90deg,var(--ok) 0 30%,var(--warn) 30% 60%,var(--alert) 60% 100%)}
  .bar i{position:absolute;top:-5px;width:4px;height:22px;background:var(--ink);border-radius:2px;
       transform:translateX(-2px);transition:left .4s}
  .ticks{position:relative;height:16px;font-size:11px;color:var(--muted);margin:0 2px 14px}
  .ticks span{position:absolute;transform:translateX(-50%);white-space:nowrap}
  .ticks span:first-child{transform:none}.ticks span:last-child{transform:translateX(-100%)}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(200px,1fr));gap:12px;margin-bottom:12px}
  .card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px 16px}
  .card h3{margin:0 0 6px;font-size:12px;text-transform:uppercase;letter-spacing:.06em;color:var(--muted)}
  .val{font-size:28px;font-weight:700}
  .val small{font-size:14px;color:var(--muted);font-weight:500}
  .chip{display:inline-block;margin-top:6px;font-size:12px;font-weight:600;padding:2px 8px;border-radius:99px;
       background:#e8ebef;color:#3b4552}
  .chip.n{background:#d9f2e3;color:#14683a}.chip.w{background:#fdebd0;color:#8a5200}.chip.a{background:#fbd5d5;color:#9b1c1c}
  .flap{display:flex;align-items:center;gap:12px}
  .flap svg{flex:none}
  .meta{font-size:12px;color:var(--muted);margin-top:6px}
  canvas{width:100%;height:220px;display:block}
  .legend{display:flex;gap:16px;font-size:12px;color:var(--muted);margin-top:6px}
  .legend i{display:inline-block;width:14px;height:3px;vertical-align:middle;margin-right:5px}
  .link{display:grid;grid-template-columns:repeat(auto-fit,minmax(120px,1fr));gap:8px;font-size:13px}
  .link b{display:block;font-size:16px}
  footer{margin-top:18px;font-size:12px;color:var(--muted);text-align:center}
</style>
</head>
<body>
<div class="wrap">
  <header>
    <div>
      <h1>Asthma Environment Monitor</h1>
      <div class="sub">Gateway &middot; live data received over LoRa 868&nbsp;MHz</div>
    </div>
    <div class="badges" id="badges"></div>
  </header>

  <div class="status" id="status">
    <div>
      <div class="lvl" id="lvl">WAITING</div>
      <div class="desc" id="desc">Waiting for the first LoRa frame from the monitoring unit&hellip;</div>
    </div>
    <div class="score"><b id="risk">&ndash;</b><small>Risk Score / 100</small></div>
  </div>
  <div class="bar"><i id="marker" style="left:0%"></i></div>
  <div class="ticks"><span style="left:0">0</span><span style="left:15%">Normal</span><span style="left:30%">30</span><span style="left:45%">Warning</span><span style="left:60%">60</span><span style="left:80%">Alert</span><span style="left:100%">100</span></div>

  <div class="grid">
    <div class="card"><h3>Temperature</h3><div class="val" id="temp">&ndash;</div><span class="chip" id="ts">&ndash;</span>
      <div class="meta">Normal 18&ndash;26 &deg;C</div></div>
    <div class="card"><h3>Humidity</h3><div class="val" id="hum">&ndash;</div><span class="chip" id="hs">&ndash;</span>
      <div class="meta">Normal 30&ndash;50 %</div></div>
    <div class="card"><h3>Air quality (gas)</h3><div class="val" id="gas">&ndash;</div><span class="chip" id="gs">&ndash;</span>
      <div class="meta" id="gasmeta">Normal &ge; 80 % of baseline</div></div>
    <div class="card"><h3>Ventilation flap</h3>
      <div class="flap">
        <svg width="46" height="46" viewBox="0 0 46 46" aria-hidden="true">
          <rect x="3" y="3" width="40" height="40" rx="6" fill="none" stroke="#9aa3ad" stroke-width="2"/>
          <line id="flapline" x1="8" y1="23" x2="38" y2="23" stroke="#1d2530" stroke-width="4" stroke-linecap="round"
                style="transform-origin:23px 23px;transition:transform .5s"/>
        </svg>
        <div><div class="val" id="flap">&ndash;</div></div>
      </div>
      <span class="chip" id="mode">&ndash;</span>
    </div>
  </div>

  <div class="card" style="margin-bottom:12px">
    <h3>Risk Score history</h3>
    <canvas id="chart"></canvas>
    <div class="legend"><span><i style="background:#1d2530"></i>Risk Score</span>
      <span><i style="background:#3b82f6"></i>Humidity (%)</span></div>
  </div>

  <div class="card">
    <h3>LoRa link</h3>
    <div class="link">
      <div>Last update<b id="age">&ndash;</b></div>
      <div>RSSI<b id="rssi">&ndash;</b></div>
      <div>SNR<b id="snr">&ndash;</b></div>
      <div>Frames received<b id="rx">&ndash;</b></div>
      <div>Frames lost<b id="lost">&ndash;</b></div>
      <div>Frame #<b id="seq">&ndash;</b></div>
    </div>
  </div>

  <footer>Connected Asthma Environment Monitor &middot; MDS A4 IoT project &middot; This device does not diagnose asthma.</footer>
</div>

<script>
const COLORS = ['#1f9d55', '#e08a00', '#d64545', '#6b7280'];
const NAMES  = ['NORMAL', 'WARNING', 'ALERT', 'CALIBRATING'];
const $ = id => document.getElementById(id);

function chip(el, score) {
  el.className = 'chip';
  if (score === 10)      { el.textContent = 'Normal';  el.classList.add('n'); }
  else if (score === 50) { el.textContent = 'Warning'; el.classList.add('w'); }
  else if (score === 100){ el.textContent = 'Alert';   el.classList.add('a'); }
  else                   { el.textContent = '–'; }
}

function describe(d) {
  if (d.sensorErr) return 'Sensor read error on the monitoring unit – showing last valid values.';
  const flapTxt = d.override
    ? ' The flap is kept closed by the user (manual override).'
    : (d.flap ? ' The ventilation flap was opened automatically.' : '');
  switch (d.level) {
    case 0: return 'Indoor conditions are favourable.';
    case 1: return 'Conditions are becoming unfavourable.' + (flapTxt || ' The system keeps monitoring closely.');
    case 2: return 'Unfavourable conditions.' + flapTxt;
    default: return 'Gas sensor warming up and measuring the clean-air baseline.';
  }
}

function fmtAge(ms) {
  const s = Math.round(ms / 1000);
  if (s < 60) return s + ' s ago';
  return Math.floor(s / 60) + ' min ' + (s % 60) + ' s ago';
}

function render(d) {
  const badges = [];
  if (!d.hasData) {
    $('status').style.background = COLORS[3];
    $('lvl').textContent = 'WAITING';
    $('desc').textContent = 'Waiting for the first LoRa frame from the monitoring unit…';
    $('badges').innerHTML = '<span>' + d.net + ' ' + d.ip + '</span>';
    return;
  }
  const lost = d.age > d.lostAfter;
  if (lost)     badges.push('<span class="lost">LORA LINK LOST</span>');
  if (d.forced) badges.push('<span class="sim">SIMULATED</span>');
  if (d.demo)   badges.push('<span>DEMO MODE</span>');
  badges.push('<span>' + d.net + ' ' + d.ip + '</span>');
  $('badges').innerHTML = badges.join('');

  $('status').style.background = lost ? '#4b5563' : COLORS[d.level];
  $('lvl').textContent = NAMES[d.level];
  $('desc').textContent = lost ? 'No data for ' + fmtAge(d.age).replace(' ago', '') + '. Last known state shown.' : describe(d);
  $('risk').textContent = d.level === 3 ? '–' : d.risk.toFixed(1);
  $('marker').style.left = Math.min(100, Math.max(0, d.risk)) + '%';

  $('temp').innerHTML = d.temp.toFixed(1) + ' <small>&deg;C</small>';
  $('hum').innerHTML  = d.hum.toFixed(1) + ' <small>%</small>';
  $('gas').innerHTML  = d.gas.toFixed(0) + ' <small>k&Omega;</small>';
  $('gasmeta').textContent = d.level === 3 ? 'Calibrating baseline…' : d.gasPct + ' % of clean-air baseline';
  chip($('ts'), d.ts); chip($('hs'), d.hs); chip($('gs'), d.gs);

  $('flap').textContent = d.flap ? 'OPEN' : 'CLOSED';
  $('flapline').style.transform = d.flap ? 'rotate(-90deg)' : 'rotate(0deg)';
  const mode = $('mode');
  mode.className = 'chip' + (d.override ? ' w' : '');
  mode.textContent = d.override ? 'Manual override (hand)' : 'Automatic';

  $('age').textContent  = fmtAge(d.age);
  $('rssi').textContent = d.rssi.toFixed(0) + ' dBm';
  $('snr').textContent  = d.snr.toFixed(1) + ' dB';
  $('rx').textContent   = d.rx;
  const total = d.rx + d.lost;
  $('lost').textContent = d.lost + (total ? ' (' + (100 * d.lost / total).toFixed(1) + ' %)' : '');
  $('seq').textContent  = d.seq;

  drawChart(d.hist);
}

function drawChart(h) {
  const c = $('chart'), dpr = window.devicePixelRatio || 1;
  const W = c.clientWidth, H = c.clientHeight;
  c.width = W * dpr; c.height = H * dpr;
  const g = c.getContext('2d');
  g.scale(dpr, dpr);
  const L = 30, R = 8, T = 8, B = 22, w = W - L - R, hh = H - T - B;
  const y = v => T + hh * (1 - v / 100);

  // Risk zones
  [[0, 30, '#1f9d5522'], [30, 60, '#e08a0022'], [60, 100, '#d6454522']].forEach(z => {
    g.fillStyle = z[2]; g.fillRect(L, y(z[1]), w, y(z[0]) - y(z[1]));
  });
  g.fillStyle = '#6b7480'; g.font = '11px sans-serif'; g.textAlign = 'right';
  [0, 30, 60, 100].forEach(v => g.fillText(v, L - 5, y(v) + 4));

  const n = h.risk.length;
  if (n < 2) {
    g.textAlign = 'center'; g.fillText('Collecting data…', L + w / 2, T + hh / 2);
    return;
  }
  const x = i => L + w * i / (n - 1);
  function line(arr, color, dash) {
    g.beginPath(); g.setLineDash(dash || []); g.strokeStyle = color; g.lineWidth = 2;
    arr.forEach((v, i) => { const px = x(i), py = y(Math.min(100, Math.max(0, v))); i ? g.lineTo(px, py) : g.moveTo(px, py); });
    g.stroke(); g.setLineDash([]);
  }
  line(h.hum, '#3b82f6', [5, 4]);
  line(h.risk, '#1d2530');

  g.textAlign = 'left';  g.fillText('-' + Math.round(h.age[0]) + ' s', L, H - 6);
  g.textAlign = 'right'; g.fillText('now', L + w, H - 6);
}

async function tick() {
  try {
    const r = await fetch('/api/data', { cache: 'no-store' });
    render(await r.json());
  } catch (e) {
    $('badges').innerHTML = '<span class="lost">GATEWAY UNREACHABLE</span>';
  }
}
tick();
setInterval(tick, 2000);
</script>
</body>
</html>
)rawliteral";

// =========================================================================
// ============================ OLED =======================================
// =========================================================================

void initOled() {
  pinMode(VEXT_CTRL_PIN, OUTPUT);
  digitalWrite(VEXT_CTRL_PIN, LOW);   // power the OLED
  delay(100);
  Wire1.begin(OLED_SDA, OLED_SCL);
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3C, true, false);
  if (!oledOk) {
    Serial.println("WARNING: OLED not detected (continuing without display)");
    return;
  }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("Asthma Env. Monitor");
  display.println("Board 2 - Gateway");
  display.println();
  display.println("Starting...");
  display.display();
}

void updateOled() {
  if (!oledOk) return;
  unsigned long age = millis() - lastRxMillis;

  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.printf("GATEWAY  %s", apMode ? "AP" : "WiFi");
  display.setCursor(0, 9);
  display.print(ipAddress);
  display.setCursor(0, 18);
  display.printf("RX %lu  lost %lu", (unsigned long)rxCount, (unsigned long)lostCount);

  if (!radioOk) {
    display.setCursor(0, 30);
    display.print("LoRa INIT FAILED");
  } else if (!hasData) {
    display.setCursor(0, 30);
    display.print("Waiting for LoRa...");
  } else {
    display.setCursor(0, 27);
    display.printf("RSSI %.0f  SNR %.1f", lastRssi, lastSnr);
    display.setTextSize(2);
    display.setCursor(0, 37);
    display.print(last.level == 3 ? "CALIB." : LEVEL_NAMES[last.level]);
    display.setTextSize(1);
    display.setCursor(0, 56);
    if (age > LINK_LOST_MS) display.print("LINK LOST");
    else display.printf("Risk %.1f %s", last.risk_x10 / 10.0, (last.flags & FLAG_FLAP_OPEN) ? "OPEN" : "CLOSED");
  }
  display.display();
}

// =========================================================================
// ============================ WI-FI ======================================
// =========================================================================

void initWiFi() {
  Serial.printf("Connecting to Wi-Fi \"%s\"", WIFI_SSID);
  if (oledOk) {
    display.clearDisplay(); display.setCursor(0, 0);
    display.println("Connecting Wi-Fi:"); display.println(WIFI_SSID); display.display();
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_TIMEOUT_MS) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    apMode = false;
    WiFi.setAutoReconnect(true);
    ipAddress = WiFi.localIP().toString();
    Serial.printf("Wi-Fi connected, IP: %s\n", ipAddress.c_str());
  } else {
    // Fallback: the gateway creates its own Wi-Fi network
    Serial.println("Wi-Fi not available -> starting Access Point");
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    apMode = true;
    ipAddress = WiFi.softAPIP().toString();
    Serial.printf("AP \"%s\" (password \"%s\"), IP: %s\n", AP_SSID, AP_PASSWORD, ipAddress.c_str());
  }

  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("Dashboard: http://%s.local or http://%s\n", MDNS_NAME, ipAddress.c_str());
  }
}

// =========================================================================
// ============================ WEB SERVER =================================
// =========================================================================

void handleRoot() {
  server.send(200, "text/html", INDEX_HTML);
}

void handleData() {
  unsigned long now = millis();
  String j;
  j.reserve(4096);

  j += "{\"hasData\":";  j += hasData ? "true" : "false";
  j += ",\"net\":\"";    j += apMode ? "AP" : "Wi-Fi";
  j += "\",\"ip\":\"";   j += ipAddress;
  j += "\",\"lostAfter\":"; j += LINK_LOST_MS;

  if (hasData) {
    j += ",\"age\":";      j += (now - lastRxMillis);
    j += ",\"seq\":";      j += last.seq;
    j += ",\"temp\":";     j += String(last.temp_x100 / 100.0, 2);
    j += ",\"hum\":";      j += String(last.hum_x100 / 100.0, 2);
    j += ",\"gas\":";      j += String(last.gas_x10 / 10.0, 1);
    j += ",\"gasPct\":";   j += last.gasRatioPct;
    j += ",\"risk\":";     j += String(last.risk_x10 / 10.0, 1);
    j += ",\"instRisk\":"; j += String(last.instRisk_x10 / 10.0, 1);
    j += ",\"ts\":";       j += last.tScore;
    j += ",\"hs\":";       j += last.hScore;
    j += ",\"gs\":";       j += last.gScore;
    j += ",\"level\":";    j += last.level;
    j += ",\"flap\":";     j += (last.flags & FLAG_FLAP_OPEN)  ? "true" : "false";
    j += ",\"override\":"; j += (last.flags & FLAG_OVERRIDE)   ? "true" : "false";
    j += ",\"demo\":";     j += (last.flags & FLAG_DEMO)       ? "true" : "false";
    j += ",\"forced\":";   j += (last.flags & FLAG_FORCED)     ? "true" : "false";
    j += ",\"sensorErr\":"; j += (last.flags & FLAG_SENSOR_ERR) ? "true" : "false";
    j += ",\"rssi\":";     j += String(lastRssi, 1);
    j += ",\"snr\":";      j += String(lastSnr, 1);
    j += ",\"rx\":";       j += rxCount;
    j += ",\"lost\":";     j += lostCount;

    // History, oldest first
    String ages, risks, hums, temps;
    int start = (historyHead - historyCount + HISTORY_SIZE) % HISTORY_SIZE;
    for (int i = 0; i < historyCount; i++) {
      const HistoryPoint& p = history[(start + i) % HISTORY_SIZE];
      if (i) { ages += ','; risks += ','; hums += ','; temps += ','; }
      ages  += String((now - p.t) / 1000.0, 0);
      risks += String(p.risk, 1);
      hums  += String(p.hum, 1);
      temps += String(p.temp, 1);
    }
    j += ",\"hist\":{\"age\":[";  j += ages;
    j += "],\"risk\":[";          j += risks;
    j += "],\"hum\":[";           j += hums;
    j += "],\"temp\":[";          j += temps;
    j += "]}";
  }
  j += "}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

void initWebServer() {
  server.on("/", handleRoot);
  server.on("/api/data", handleData);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
  Serial.println("Web server started on port 80");
}

// =========================================================================
// ============================ LORA =======================================
// =========================================================================

// Called by the SX1262 DIO1 interrupt when a frame has been received.
// Keep it minimal: just raise a flag, the work is done in loop().
void IRAM_ATTR onLoRaReceive() {
  rxFlag = true;
}

void initLoRa() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);

#if RADIOLIB_VERSION_MAJOR >= 8
  radio.tcxoVoltage = RadioLibTCXOVoltage_t::Voltage1V8;   // Heltec V3 TCXO
  ConfigLoRa_t cfg;
  cfg.frequency       = LORA_FREQ_HZ;
  cfg.bandwidth       = LORA_BW_HZ;
  cfg.spreadingFactor = LORA_SF;
  cfg.codingRate      = LORA_CR;
  cfg.syncWord        = LORA_SYNC_WORD;
  cfg.power           = LORA_TX_POWER;
  cfg.preambleLength  = LORA_PREAMBLE;
  int16_t state = radio.begin(cfg);
#else
  int16_t state = radio.begin(LORA_FREQ_HZ / 1.0e6, LORA_BW_HZ / 1.0e3, LORA_SF, LORA_CR,
                              LORA_SYNC_WORD, LORA_TX_POWER, LORA_PREAMBLE,
                              1.8 /* TCXO voltage */, false);
#endif

  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("ERROR: LoRa init failed (code %d)\n", state);
    radioOk = false;
    return;
  }

  radio.setDio1Action(onLoRaReceive);
  state = radio.startReceive();          // continuous receive mode
  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("ERROR: LoRa startReceive failed (code %d)\n", state);
    radioOk = false;
    return;
  }
  radioOk = true;
  Serial.printf("LoRa listening on %.3f MHz, SF%d\n", LORA_FREQ_HZ / 1.0e6, LORA_SF);
}

void addHistory(const TelemetryPacket& p) {
  history[historyHead] = { millis(), p.risk_x10 / 10.0f, p.hum_x100 / 100.0f,
                           p.temp_x100 / 100.0f, p.gasRatioPct };
  historyHead = (historyHead + 1) % HISTORY_SIZE;
  if (historyCount < HISTORY_SIZE) historyCount++;
}

void handleLoRa() {
  if (!rxFlag) return;
  rxFlag = false;

  uint8_t buf[64];
  size_t len = radio.getPacketLength();
  if (len > sizeof(buf)) len = sizeof(buf);
  int16_t state = radio.readData(buf, len);

  if (state == RADIOLIB_ERR_CRC_MISMATCH) {
    badCount++;
    Serial.println("LoRa: CRC error, frame dropped");
    return;
  }
  if (state != RADIOLIB_ERR_NONE) {
    badCount++;
    Serial.printf("LoRa: read error %d\n", state);
    return;
  }

  // Validate: right size, our magic byte, our protocol version
  TelemetryPacket p;
  if (len != sizeof(TelemetryPacket)) {
    badCount++;
    Serial.printf("LoRa: ignored frame of %u bytes (not ours)\n", (unsigned)len);
    return;
  }
  memcpy(&p, buf, sizeof(p));
  if (p.magic != PACKET_MAGIC || p.version != PACKET_VERSION || p.level > 3) {
    badCount++;
    Serial.println("LoRa: ignored frame (bad magic/version)");
    return;
  }

  // Lost frames from the sequence number (uint16 arithmetic handles wrap-around)
  if (hasData) {
    uint16_t gap = (uint16_t)(p.seq - lastSeq);
    if (gap == 0) {
      return;                               // duplicate
    } else if (gap < 1000) {
      lostCount += gap - 1;
    } else {
      Serial.println("LoRa: sequence restarted (sender rebooted)");
    }
  }
  lastSeq = p.seq;

  last = p;
  hasData = true;
  lastRxMillis = millis();
  lastRssi = radio.getRSSI();
  lastSnr  = radio.getSNR();
  rxCount++;
  addHistory(p);

  Serial.printf("RX #%u  T=%.2fC H=%.2f%% Gas=%.1fk (%u%%)  Risk=%.1f %s  Flap=%s%s  RSSI=%.0f SNR=%.1f\n",
                p.seq, p.temp_x100 / 100.0, p.hum_x100 / 100.0, p.gas_x10 / 10.0, p.gasRatioPct,
                p.risk_x10 / 10.0, LEVEL_NAMES[p.level],
                (p.flags & FLAG_FLAP_OPEN) ? "OPEN" : "CLOSED",
                (p.flags & FLAG_OVERRIDE) ? " (MANUAL)" : "",
                lastRssi, lastSnr);
}

// =========================================================================
// ============================ SETUP / LOOP ===============================
// =========================================================================

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== Asthma Environment Monitor - Board 2 (Gateway) ===");

  initOled();
  initLoRa();
  initWiFi();
  initWebServer();
  updateOled();
}

void loop() {
  handleLoRa();
  server.handleClient();

  if (millis() - lastOled >= 1000) {
    lastOled = millis();
    updateOled();
  }
}