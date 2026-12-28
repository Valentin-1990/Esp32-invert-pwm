// Перемикач керування НРК: пульт HotRC DS600 <-> ArduPilot
// Плата: ESP32-C3 Super Mini. Бібліотеки: лише з пакета esp32 by Espressif.
//
// CH3 приймача -> дільник -> GPIO3   (кнопка, перемикає режим)
// CH5 приймача -> дільник -> GPIO5   (ознака, що пульт на зв'язку)
// GPIO10       -> вхід PWM-реле      (реле вимкнене = ArduPilot)
//
// Веб-сторінка: Wi-Fi NRK-SWITCH, адреса http://192.168.4.1

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <esp_task_wdt.h>

const int PIN_CH3 = 3;
const int PIN_CH5 = 5;
const int PIN_OUT = 10;
const int PIN_LED = 8;    // вбудований світлодіод, світить при LOW
const int PIN_BOOT = 9;   // кнопка BOOT: увімкнути Wi-Fi

const char *AP_SSID = "NRK-SWITCH";
const char *AP_PASS_DEFAULT = "nrk12345";  // змініть на сторінці!

struct Chan {
  volatile uint32_t rise = 0, seen = 0;
  volatile uint16_t width = 0;
};

// ---LOGIC-BEGIN---
struct Cfg {
  uint16_t linkMin = 800, linkMax = 1300;    // CH5: пульт на зв'язку
  uint16_t pressMin = 1700, pressMax = 2200; // CH3: кнопка натиснута
  uint16_t relMin = 800, relMax = 1300;      // CH3: кнопка відпущена
  uint16_t outArdu = 1000, outManual = 2000; // вихід на реле, мкс
  uint16_t holdMs = 100;                     // скільки тримати кнопку
  uint16_t lostMs = 150;                     // через скільки вважати зв'язок втраченим
  uint16_t apMin = 5;                        // Wi-Fi після старту, хв (0 = лише кнопкою BOOT)
};

struct Logic {
  bool manual = false;  // при старті завжди ArduPilot
  bool ready = false;   // кнопку вже бачили відпущеною
  bool link = false;
  uint32_t badMs = 100000, highMs = 0, lowMs = 0;
};

bool inRange(uint16_t v, uint16_t a, uint16_t b) { return v >= a && v <= b; }

// p3, p5: довжина імпульсу в мкс, 0 = немає сигналу
void stepLogic(Logic &s, const Cfg &c, uint16_t p3, uint16_t p5, uint32_t dt) {
  if (!inRange(p5, c.linkMin, c.linkMax)) {
    if (s.badMs < 100000) s.badMs += dt;
    s.highMs = s.lowMs = 0;
    if (s.badMs >= c.lostMs) {
      s.link = false;
      s.manual = false;
      s.ready = false;
    }
    return;
  }
  s.badMs = 0;
  s.link = true;
  if (inRange(p3, c.pressMin, c.pressMax)) {
    s.lowMs = 0;
    if (s.highMs < 100000) s.highMs += dt;
    if (s.highMs >= c.holdMs && s.ready) {
      s.manual = !s.manual;
      s.ready = false;  // наступне натискання лише після відпускання
    }
  } else if (inRange(p3, c.relMin, c.relMax)) {
    s.highMs = 0;
    if (s.lowMs < 100000) s.lowMs += dt;
    if (s.lowMs >= c.holdMs) s.ready = true;
  } else {
    s.highMs = s.lowMs = 0;
  }
}

const char *checkCfg(const Cfg &c) {
  if (c.linkMin < 500 || c.linkMax > 2500 || c.linkMin >= c.linkMax) return "Помилка в межах CH5";
  if (c.pressMin < 500 || c.pressMax > 2500 || c.pressMin >= c.pressMax) return "Помилка в межах «натиснута»";
  if (c.relMin < 500 || c.relMax > 2500 || c.relMin >= c.relMax) return "Помилка в межах «відпущена»";
  if (c.pressMin <= c.relMax && c.relMin <= c.pressMax) return "Межі «натиснута» і «відпущена» перетинаються";
  if (c.outArdu < 500 || c.outArdu > 2500 || c.outManual < 500 || c.outManual > 2500) return "Вихід має бути 500-2500 мкс";
  if (c.outArdu == c.outManual) return "Виходи ArduPilot і пульт однакові";
  if (c.holdMs < 40 || c.holdMs > 3000) return "Утримання кнопки: 40-3000 мс";
  if (c.lostMs < 40 || c.lostMs > 3000) return "Втрата зв'язку: 40-3000 мс";
  if (c.apMin > 1440) return "Wi-Fi: 0-1440 хв";
  return nullptr;
}
// ---LOGIC-END---

Cfg cfg;
Logic logic_;
volatile uint16_t live3 = 0, live5 = 0, liveOut = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
Preferences prefs;
WebServer server(80);
bool apOn = false;
uint32_t apLastUse = 0;
uint32_t apWindowMs = 0;

// ---------- вхід ----------
Chan c3, c5;

void IRAM_ATTR edge(Chan &c, int pin) {
  uint32_t now = micros();
  if (digitalRead(pin)) {
    c.rise = now;
  } else {
    uint32_t w = now - c.rise;
    if (w >= 300 && w <= 3000) {
      c.width = w;
      c.seen = now;
    }
  }
}
void IRAM_ATTR isr3() { edge(c3, PIN_CH3); }
void IRAM_ATTR isr5() { edge(c5, PIN_CH5); }

uint16_t readChan(Chan &c) {
  noInterrupts();
  uint16_t w = c.width;
  uint32_t age = micros() - c.seen;
  if (age > 60000) c.width = 0;  // понад 60 мс без імпульсу = немає сигналу
  interrupts();
  return age > 60000 ? 0 : w;
}

// ---------- вихід, 50 Гц ----------
const int PWM_BITS = 14;

void outBegin() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_OUT, 50, PWM_BITS);
#else
  ledcSetup(0, 50, PWM_BITS);
  ledcAttachPin(PIN_OUT, 0);
#endif
}

void outWrite(uint16_t us) {
  uint32_t duty = ((uint32_t)us << PWM_BITS) / 20000;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_OUT, duty);
#else
  ledcWrite(0, duty);
#endif
}

// Керування в окремій задачі: веб-сторінка не може його загальмувати.
void controlTask(void *) {
  esp_task_wdt_add(NULL);
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    uint16_t p3 = readChan(c3), p5 = readChan(c5);
    portENTER_CRITICAL(&mux);
    stepLogic(logic_, cfg, p3, p5, 10);
    bool manual = logic_.manual;
    uint16_t out = manual ? cfg.outManual : cfg.outArdu;
    portEXIT_CRITICAL(&mux);
    live3 = p3;
    live5 = p5;
    if (out != liveOut) {
      outWrite(out);
      liveOut = out;
    }
    digitalWrite(PIN_LED, manual ? LOW : HIGH);
    esp_task_wdt_reset();
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
  }
}

// ---------- налаштування ----------
struct Field { const char *key; uint16_t Cfg::*ptr; };
const Field FIELDS[] = {
  {"linkMin", &Cfg::linkMin}, {"linkMax", &Cfg::linkMax},
  {"pressMin", &Cfg::pressMin}, {"pressMax", &Cfg::pressMax},
  {"relMin", &Cfg::relMin}, {"relMax", &Cfg::relMax},
  {"outArdu", &Cfg::outArdu}, {"outManual", &Cfg::outManual},
  {"holdMs", &Cfg::holdMs}, {"lostMs", &Cfg::lostMs}, {"apMin", &Cfg::apMin},
};

void loadCfg() {
  Cfg n;
  for (const Field &f : FIELDS) n.*(f.ptr) = prefs.getUShort(f.key, n.*(f.ptr));
  if (!checkCfg(n)) cfg = n;  // пошкоджені дані -> заводські значення
}

// ---------- веб ----------
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="uk"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>НРК перемикач</title><style>
body{font:16px sans-serif;margin:0 auto;padding:12px;max-width:520px;background:#15181c;color:#e8eaed}
h2{font-size:17px;margin:20px 0 8px}#mode{padding:16px;border-radius:8px;text-align:center;font-size:22px;font-weight:bold;background:#444}
#mode.a{background:#1b5e9b}#mode.m{background:#a85400}#mode.x{background:#8b1e1e}
.r{display:flex;gap:8px;align-items:center;margin:8px 0;flex-wrap:wrap}.r>span:first-child{flex:1 1 150px}
.bar{height:10px;background:#333;border-radius:5px;overflow:hidden}.bar i{display:block;height:100%;width:0;background:#5aa9e6}
input{width:72px;padding:8px;font-size:16px;background:#22262b;color:#fff;border:1px solid #555;border-radius:6px}
input[type=password]{width:150px}button{padding:9px 12px;font-size:15px;border:0;border-radius:6px;background:#3a4048;color:#fff}
.go{width:100%;background:#2e7d32;padding:13px;margin-top:12px}small{color:#aab}#msg{min-height:22px;margin-top:8px}
</style></head><body><div id="mode">...</div><p id="info"></p>
<h2>Монітор</h2>
<div>CH3 (кнопка): <b id="v3">-</b> мкс <small id="s3"></small></div><div class="bar"><i id="b3"></i></div>
<div style="margin-top:10px">CH5 (зв'язок): <b id="v5">-</b> мкс <small id="s5"></small></div><div class="bar"><i id="b5"></i></div>
<p>Вихід на реле: <b id="vo">-</b> мкс <button type="button" id="rst">Скинути мін/макс</button></p>
<form id="f"><h2>Входи, мкс</h2>
<div class="r"><span>CH5: пульт на зв'язку</span><input name="linkMin" type="number"><input name="linkMax" type="number"><button type="button" data-c="5" data-k="link">Взяти</button></div>
<div class="r"><span>CH3: натиснута</span><input name="pressMin" type="number"><input name="pressMax" type="number"><button type="button" data-c="3" data-k="press">Взяти</button></div>
<div class="r"><span>CH3: відпущена</span><input name="relMin" type="number"><input name="relMax" type="number"><button type="button" data-c="3" data-k="rel">Взяти</button></div>
<small>«Взяти» ставить межі ±200 від поточного значення.</small>
<h2>Вихід на реле, мкс</h2>
<div class="r"><span>ArduPilot</span><input name="outArdu" type="number"></div>
<div class="r"><span>Пульт</span><input name="outManual" type="number"></div>
<h2>Час</h2>
<div class="r"><span>Тримати кнопку, мс</span><input name="holdMs" type="number"></div>
<div class="r"><span>Втрата зв'язку, мс</span><input name="lostMs" type="number"></div>
<div class="r"><span>Wi-Fi після старту, хв<br><small>0 = лише кнопкою BOOT</small></span><input name="apMin" type="number"></div>
<div class="r"><span>Новий пароль Wi-Fi<br><small>8-63 символи; порожньо = без змін</small></span><input name="pass" type="password" autocomplete="new-password"></div>
<button class="go">Зберегти</button><small>Після збереження керування переходить на ArduPilot.</small></form><div id="msg"></div>
<script>
const $=i=>document.getElementById(i),f=$('f');let L={},mm={};
function show(n,v){L[n]=v;$('v'+n).textContent=v||'немає';$('b'+n).style.width=v?Math.max(0,Math.min(100,(v-500)/20))+'%':'0';
if(v){let m=mm[n]||(mm[n]=[v,v]);m[0]=Math.min(m[0],v);m[1]=Math.max(m[1],v)}$('s'+n).textContent=mm[n]?'мін '+mm[n][0]+' / макс '+mm[n][1]:''}
async function tick(){try{const s=await(await fetch('/api/state',{signal:AbortSignal.timeout(2000)})).json();show(3,s.ch3);show(5,s.ch5);$('vo').textContent=s.out;
$('mode').className=s.manual?'m':'a';$('mode').textContent=s.manual?'ПУЛЬТ':'ARDUPILOT';
$('info').textContent=(s.link?"CH5 у межах «зв'язок є»":"CH5 поза межами: зв'язку немає")+', працює '+s.up+' с'}
catch(e){$('mode').className='x';$('mode').textContent="НЕМАЄ ЗВ'ЯЗКУ З ПЛАТОЮ"}setTimeout(tick,200)}
async function load(){try{const c=await(await fetch('/api/cfg')).json();for(const k in c)f[k].value=c[k]}catch(e){setTimeout(load,1000)}}
document.querySelectorAll('[data-k]').forEach(b=>b.onclick=()=>{const v=L[b.dataset.c];if(!v){$('msg').textContent='Немає сигналу';return}
f[b.dataset.k+'Min'].value=Math.max(500,v-200);f[b.dataset.k+'Max'].value=Math.min(2500,v+200);$('msg').textContent='Не забудьте зберегти'});
$('rst').onclick=()=>{mm={}};
f.onsubmit=async e=>{e.preventDefault();try{const r=await fetch('/api/cfg',{method:'POST',body:new URLSearchParams(new FormData(f))});
$('msg').textContent=await r.text();if(r.ok)f.pass.value=''}catch(e){$('msg').textContent='Не вдалося зберегти'}};
load();tick();
</script></body></html>)HTML";

void sendState() {
  portENTER_CRITICAL(&mux);
  bool manual = logic_.manual, link = logic_.link;
  portEXIT_CRITICAL(&mux);
  char b[140];
  snprintf(b, sizeof b, "{\"ch3\":%u,\"ch5\":%u,\"out\":%u,\"manual\":%s,\"link\":%s,\"up\":%lu}",
           (unsigned)live3, (unsigned)live5, (unsigned)liveOut, manual ? "true" : "false",
           link ? "true" : "false", (unsigned long)(millis() / 1000));
  server.send(200, "application/json", b);
}

void sendCfg() {
  String j = "{";
  for (const Field &f : FIELDS) {
    if (j.length() > 1) j += ",";
    j += String("\"") + f.key + "\":" + String(cfg.*(f.ptr));
  }
  server.send(200, "application/json", j + "}");
}

void saveCfg() {
  const char *TXT = "text/plain; charset=utf-8";
  Cfg n = cfg;
  for (const Field &f : FIELDS) {
    if (!server.hasArg(f.key)) continue;
    String a = server.arg(f.key);
    long v = a.toInt();
    if (a.length() == 0 || v < 0 || v > 65535) {
      server.send(400, TXT, "Некоректне число");
      return;
    }
    n.*(f.ptr) = v;
  }
  if (const char *err = checkCfg(n)) {
    server.send(400, TXT, err);
    return;
  }
  String pass = server.arg("pass");
  if (pass.length() && (pass.length() < 8 || pass.length() > 63)) {
    server.send(400, TXT, "Пароль: 8-63 символи");
    return;
  }
  bool ok = true;
  for (const Field &f : FIELDS) ok &= prefs.putUShort(f.key, n.*(f.ptr)) > 0;
  if (pass.length()) ok &= prefs.putString("pass", pass) > 0;

  portENTER_CRITICAL(&mux);
  cfg = n;
  logic_ = Logic();  // нові межі -> починаємо з ArduPilot
  portEXIT_CRITICAL(&mux);
  apWindowMs = n.apMin ? n.apMin * 60000UL : 300000UL;

  if (!ok) server.send(500, TXT, "Діє зараз, але в пам'ять не записалося");
  else server.send(200, TXT, pass.length() ? "Збережено. Новий пароль діє після перезапуску" : "Збережено");
}

void apStart() {
  apLastUse = millis();
  if (apOn) return;
  String pass = prefs.getString("pass", AP_PASS_DEFAULT);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, pass.c_str(), 1, 0, 2);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);  // мала потужність: менше завад пульту 2.4 ГГц
  server.begin();
  apOn = true;
}

void apStop() {
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  apOn = false;
}

void setup() {
  outBegin();
  outWrite(cfg.outArdu);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);
  pinMode(PIN_BOOT, INPUT_PULLUP);
  pinMode(PIN_CH3, INPUT_PULLDOWN);
  pinMode(PIN_CH5, INPUT_PULLDOWN);
  prefs.begin("nrk", false);
  loadCfg();
  attachInterrupt(digitalPinToInterrupt(PIN_CH3), isr3, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_CH5), isr5, CHANGE);
  xTaskCreate(controlTask, "control", 4096, NULL, 10, NULL);

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/api/state", HTTP_GET, sendState);
  server.on("/api/cfg", HTTP_GET, sendCfg);
  server.on("/api/cfg", HTTP_POST, saveCfg);

  apWindowMs = cfg.apMin ? cfg.apMin * 60000UL : 300000UL;
  if (cfg.apMin) apStart();
}

void loop() {
  if (digitalRead(PIN_BOOT) == LOW) apStart();
  if (apOn) {
    server.handleClient();
    if (WiFi.softAPgetStationNum() > 0) apLastUse = millis();
    if (millis() - apLastUse > apWindowMs) apStop();
  }
  delay(2);
}
