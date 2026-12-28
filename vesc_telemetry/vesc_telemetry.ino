// Телеметрія двох VESC -> ArduPilot (MAVLink 2) на ESP32-C3 Super Mini.
// Окрема плата, не та, що керує реле. Додаткові бібліотеки не потрібні.
//
// VESC1 UART TX -> GPIO4,  VESC1 UART RX <- GPIO5   (VESC2 читається через VESC1 по CAN)
// Польотник  TX -> GPIO20, польотник RX  <- GPIO21
// Спільний GND.
//
// До VESC надсилаються лише запити на читання, команд керування моторами тут немає.
// Arduino IDE: ESP32C3 Dev Module, USB CDC On Boot: Enabled.

#if !ARDUINO_USB_CDC_ON_BOOT
#error "Увімкніть Tools -> USB CDC On Boot: Enabled"
#endif

// ---------- налаштування ----------
const uint32_t VESC_BAUD = 115200;   // як у VESC Tool
const uint32_t FC_BAUD = 115200;     // як SERIALx_BAUD (115)
const int VESC2_CAN_ID = -1;         // -1 = знайти автоматично
const uint8_t SYS_ID = 1;            // як SYSID_THISMAV в ArduPilot
const uint8_t COMP_ID = 180;         // MAV_COMP_ID_BATTERY
const uint8_t BATT_ID = 0;           // номер батареї на станції
const int POLE_PAIRS = 7;            // пари полюсів мотора: ВКАЖІТЬ СВОЇ
const bool SEND_NAMED = true;        // окремі значення V1_RPM, V1_A, V1_TFET, V1_TMOT...

const int PIN_VESC_RX = 4, PIN_VESC_TX = 5;
const int PIN_FC_RX = 20, PIN_FC_TX = 21;

// ---PROTO-BEGIN---
struct Vals {
  float tFet = 0, tMot = 0, motorA = 0, inA = 0, duty = 0, erpm = 0, volt = 0, ah = 0, ahChg = 0;
  uint8_t fault = 0;
  int id = -1;
};

uint16_t crc16(const uint8_t *d, size_t n) {  // XMODEM, як у VESC
  uint16_t c = 0;
  while (n--) {
    c ^= (uint16_t)(*d++) << 8;
    for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1;
  }
  return c;
}

size_t vescPack(uint8_t *out, const uint8_t *p, uint8_t n) {
  out[0] = 2;
  out[1] = n;
  memcpy(out + 2, p, n);
  uint16_t c = crc16(p, n);
  out[n + 2] = c >> 8;
  out[n + 3] = c & 0xFF;
  out[n + 4] = 3;
  return n + 5;
}

struct VescParser {
  uint8_t buf[260];
  size_t pos = 0;
  // повертає довжину даних (вони в buf + 2), коли пакет цілий
  size_t feed(uint8_t b) {
    if (pos == 0) {
      if (b == 2) buf[pos++] = b;
      return 0;
    }
    if (pos == 1 && b == 0) { pos = 0; return 0; }
    buf[pos++] = b;
    size_t n = buf[1];
    if (pos < n + 5) return 0;
    pos = 0;
    uint16_t c = ((uint16_t)buf[n + 2] << 8) | buf[n + 3];
    return (buf[n + 4] == 3 && crc16(buf + 2, n) == c) ? n : 0;
  }
};

float be16(const uint8_t *p, float k) { return (int16_t)(((uint16_t)p[0] << 8) | p[1]) / k; }
float be32(const uint8_t *p, float k) {
  return (int32_t)(((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]) / k;
}

bool parseValues(const uint8_t *p, size_t n, Vals &v) {  // відповідь COMM_GET_VALUES
  if (n < 59 || p[0] != 4) return false;
  v.tFet = be16(p + 1, 10);
  v.tMot = be16(p + 3, 10);
  v.motorA = be32(p + 5, 100);
  v.inA = be32(p + 9, 100);
  v.duty = be16(p + 21, 1000);
  v.erpm = be32(p + 23, 1);
  v.volt = be16(p + 27, 10);
  v.ah = be32(p + 29, 10000);
  v.ahChg = be32(p + 33, 10000);
  v.fault = p[53];
  v.id = p[58];
  return true;
}

uint16_t mavCrc(uint16_t c, uint8_t b) {
  uint8_t t = b ^ (uint8_t)c;
  t ^= t << 4;
  return (c >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4);
}

size_t mavPack(uint8_t *out, uint32_t id, uint8_t extra, const uint8_t *p, uint8_t n,
               uint8_t seq, uint8_t sys, uint8_t comp) {
  while (n > 1 && p[n - 1] == 0) n--;  // MAVLink 2 відкидає нулі в кінці
  const uint8_t h[10] = {0xFD, n, 0, 0, seq, sys, comp, (uint8_t)id, (uint8_t)(id >> 8), (uint8_t)(id >> 16)};
  memcpy(out, h, 10);
  memcpy(out + 10, p, n);
  uint16_t c = 0xFFFF;
  for (int i = 1; i < 10 + n; i++) c = mavCrc(c, out[i]);
  c = mavCrc(c, extra);
  out[10 + n] = c & 0xFF;
  out[11 + n] = c >> 8;
  return n + 12;
}

void le16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
void le32(uint8_t *p, uint32_t v) { le16(p, v); le16(p + 2, v >> 16); }
long lim(float v, long a, long b) { return v < a ? a : v > b ? b : (long)(v < 0 ? v - 0.5f : v + 0.5f); }

// BATTERY_STATUS: обидва VESC живляться від однієї батареї
void fillBattery(uint8_t *p, const Vals *v, const bool *ok, uint8_t battId) {
  memset(p, 0, 54);
  bool both = ok[0] && ok[1];
  float volt = both ? (v[0].volt + v[1].volt) / 2 : ok[0] ? v[0].volt : v[1].volt;
  float amp = v[0].inA + v[1].inA;
  float ah = v[0].ah - v[0].ahChg + v[1].ah - v[1].ahChg;
  le32(p, both ? lim(ah * 1000, 0, 100000000) : -1);
  le32(p + 4, -1);
  le16(p + 8, 32767);
  uint32_t mv = lim(volt * 1000, 0, 200000);
  for (int i = 0; i < 10; i++) {  // понад 65,5 В ділиться на кілька полів
    uint16_t part = mv > 65534 ? 65534 : mv;
    le16(p + 10 + i * 2, (i == 0 || part) ? part : 65535);
    mv -= part;
  }
  le16(p + 30, both ? lim(amp * 100, -32767, 32767) : -1);
  p[32] = battId;
  p[35] = 0xFF;  // відсоток заряду невідомий
}

void fillEsc(uint8_t *p, const Vals *v, const bool *ok, int polePairs, uint16_t *count) {
  memset(p, 0, 44);
  for (int i = 0; i < 2; i++) {
    if (!ok[i]) continue;
    le16(p + i * 2, lim(v[i].volt * 100, 0, 65535));
    le16(p + 8 + i * 2, lim(fabsf(v[i].inA) * 100, 0, 65535));
    le16(p + 16 + i * 2, lim((v[i].ah - v[i].ahChg) * 1000, 0, 65535));
    le16(p + 24 + i * 2, lim(fabsf(v[i].erpm) / polePairs, 0, 65535));
    le16(p + 32 + i * 2, ++count[i]);
    p[40 + i] = lim(v[i].tFet, 0, 255);
  }
}
// ---PROTO-END---

HardwareSerial vescSer(1);
HardwareSerial &fc = Serial0;
VescParser parser;
Vals vals[2];
uint32_t seen[2] = {0, 0};
bool alive[2] = {false, false};
bool reported[2] = {false, false};
uint8_t lastFault[2] = {0, 0};
uint16_t escCount[2] = {0, 0};
int can2 = VESC2_CAN_ID;
int waiting = -1;  // чию відповідь чекаємо: 0, 1 або -1
uint32_t pingUntil = 0;
uint8_t seq = 0;

void sendMav(uint32_t id, uint8_t extra, const uint8_t *p, uint8_t n) {
  uint8_t b[300];
  size_t len = mavPack(b, id, extra, p, n, seq++, SYS_ID, COMP_ID);
  fc.write(b, len);
}

void sendText(uint8_t severity, const char *t) {
  uint8_t p[54] = {0};
  p[0] = severity;
  strncpy((char *)p + 1, t, 50);
  sendMav(253, 83, p, 54);
  Serial.println(t);
}

void sendNamed(int i, const char *name, float value) {
  uint8_t p[18] = {0};
  char nm[11];
  snprintf(nm, sizeof nm, "V%d_%s", i + 1, name);
  le32(p, millis());
  memcpy(p + 4, &value, 4);
  strncpy((char *)p + 8, nm, 10);
  sendMav(251, 170, p, 18);
}

void sendVesc(const uint8_t *p, uint8_t n) {
  uint8_t b[16];
  vescSer.write(b, vescPack(b, p, n));
}

void onPacket(const uint8_t *p, size_t n) {
  if (p[0] == 62) {  // відповідь на пошук по CAN
    pingUntil = 0;
    if (n >= 2) can2 = p[1];
    Serial.printf("CAN: found %d device(s), VESC2 id %d\n", (int)n - 1, can2);
    return;
  }
  Vals v;
  if (waiting < 0 || !parseValues(p, n, v)) return;
  bool from2 = can2 >= 0 && v.id == can2;
  if (from2 != (waiting == 1)) return;  // запізніла відповідь від іншого VESC
  vals[waiting] = v;
  seen[waiting] = millis();
  alive[waiting] = true;
  waiting = -1;
}

void poll() {  // кожні 100 мс по черзі
  static int turn = 0;
  static uint32_t nextPing = 0;
  uint32_t now = millis();
  if (pingUntil && (int32_t)(now - pingUntil) < 0) return;  // триває пошук
  pingUntil = 0;
  if (can2 < 0 && alive[0] && (int32_t)(now - nextPing) >= 0) {
    const uint8_t q[] = {62};
    sendVesc(q, 1);
    waiting = -1;
    pingUntil = now + 5000;
    nextPing = now + 15000;
    return;
  }
  if (turn == 1 && can2 >= 0) {
    const uint8_t q[] = {34, (uint8_t)can2, 4};
    sendVesc(q, 3);
  } else {
    turn = 0;
    const uint8_t q[] = {4};
    sendVesc(q, 1);
  }
  waiting = turn;
  turn ^= 1;
}

void report() {  // раз на секунду
  static uint32_t n = 0;
  uint32_t now = millis();
  const uint8_t hb[9] = {0, 0, 0, 0, 18, 8, 0, 4, 3};
  sendMav(0, 50, hb, 9);

  for (int i = 0; i < 2; i++) {
    char t[51];
    if (alive[i] && now - seen[i] > 2000 && !pingUntil) alive[i] = false;
    if (!alive[i] && !reported[i] && now > 25000) {
      snprintf(t, sizeof t, "VESC%d: no data", i + 1);
      sendText(4, t);
      reported[i] = true;
    }
    if (alive[i] && reported[i]) {
      snprintf(t, sizeof t, "VESC%d: data OK", i + 1);
      sendText(6, t);
      reported[i] = false;
    }
    if (alive[i] && vals[i].fault != lastFault[i]) {
      lastFault[i] = vals[i].fault;
      if (lastFault[i]) snprintf(t, sizeof t, "VESC%d: FAULT code %d", i + 1, lastFault[i]);
      else snprintf(t, sizeof t, "VESC%d: fault cleared", i + 1);
      sendText(lastFault[i] ? 3 : 6, t);
    }
  }

  if (alive[0] || alive[1]) {
    uint8_t p[54];
    fillBattery(p, vals, alive, BATT_ID);
    sendMav(147, 154, p, 54);
    fillEsc(p, vals, alive, POLE_PAIRS, escCount);
    sendMav(11030, 144, p, 44);
  }
  for (int i = 0; i < 2; i++) {
    if (!alive[i]) {
      Serial.printf("VESC%d: ---\n", i + 1);
      continue;
    }
    const Vals &v = vals[i];
    if (SEND_NAMED && n % 2 == 0) {
      sendNamed(i, "RPM", v.erpm / POLE_PAIRS);
      sendNamed(i, "A", v.inA);
      sendNamed(i, "TFET", v.tFet);
      sendNamed(i, "TMOT", v.tMot);
    }
    Serial.printf("VESC%d id=%d: %.1f V, %.1f A, %.0f rpm, FET %.1f C, motor %.1f C, %.2f Ah, fault %d\n",
                  i + 1, v.id, v.volt, v.inA, v.erpm / POLE_PAIRS, v.tFet, v.tMot, v.ah - v.ahChg, v.fault);
  }
  n++;
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);  // не чекати, якщо USB не підключений
  vescSer.begin(VESC_BAUD, SERIAL_8N1, PIN_VESC_RX, PIN_VESC_TX);
  fc.begin(FC_BAUD, SERIAL_8N1, PIN_FC_RX, PIN_FC_TX);
}

void loop() {
  static uint32_t tPoll = 0, tReport = 0;
  while (vescSer.available()) {
    size_t n = parser.feed(vescSer.read());
    if (n) onPacket(parser.buf + 2, n);
  }
  while (fc.available()) fc.read();  // вхідне від польотника не потрібне
  uint32_t now = millis();
  if (now - tPoll >= 100) {
    tPoll = now;
    parser.pos = 0;  // обірваний пакет не блокує наступний
    poll();
  }
  if (now - tReport >= 1000) {
    tReport = now;
    report();
  }
}
