#include <Arduino.h>
#include <TFT_eSPI.h>
#include <Adafruit_MAX31865.h>
#include <Preferences.h>

#define USE_SENSOR 1          // 0 = temperatura simulada

// ---------------- Pines ----------------
constexpr uint8_t PIN_UP = 15, PIN_DOWN = 16, PIN_CAL = 17, PIN_SET = 18;
constexpr uint8_t PIN_MAX_CS = 10, PIN_SD_CS = 14;

// ---------------- MAX31865 ----------------
constexpr float RREF = 430.0f;   // AJUSTA según el marcado SMD de tu módulo (431=430, 401=400)
constexpr float RNOM = 100.0f;   // PT100

// ---------------- Pantalla ----------------
constexpr int VW = 272, VH = 100, SCREEN_W = 320, SCREEN_H = 240;
constexpr int VX = (SCREEN_W - VW) / 2;
constexpr int VY = SCREEN_H - VH - 4;

TFT_eSPI tft;
TFT_eSprite spr(&tft);
Adafruit_MAX31865* rtd = nullptr;
Preferences prefs;

// ---------------- Botones ----------------
constexpr uint32_t DEBOUNCE_MS = 30, LONG_MS = 3000, REPEAT_DELAY = 500, REPEAT_PERIOD = 100;

struct Button {
  uint8_t pin;
  bool stable = false, lastRaw = false, longFired = false;
  uint32_t tChange = 0, tPress = 0, tRepeat = 0;
  bool pressedEvent = false, releasedEvent = false, longEvent = false, repeatEvent = false;

  explicit Button(uint8_t p) : pin(p) {}
  void begin() { pinMode(pin, INPUT_PULLUP); }
  void update(uint32_t now) {
    pressedEvent = releasedEvent = longEvent = repeatEvent = false;
    bool raw = (digitalRead(pin) == LOW);
    if (raw != lastRaw) { lastRaw = raw; tChange = now; }
    if ((now - tChange) >= DEBOUNCE_MS && raw != stable) {
      stable = raw;
      if (stable) { pressedEvent = true; tPress = now; tRepeat = now + REPEAT_DELAY; longFired = false; }
      else        { releasedEvent = true; }
    }
    if (stable) {
      if (!longFired && (now - tPress) >= LONG_MS) { longFired = true; longEvent = true; }
      if ((int32_t)(now - tRepeat) >= 0) { repeatEvent = true; tRepeat += REPEAT_PERIOD; }
    }
  }
};
Button btnUp(PIN_UP), btnDown(PIN_DOWN), btnCal(PIN_CAL), btnSet(PIN_SET);

// ---------------- Estado del sistema ----------------
enum class State : uint8_t { MONITOR, SETPOINT, CALIB, ALARM };
enum class Cause : uint8_t { NONE, SENSOR, OVERCURRENT, MANUAL };
State state = State::MONITOR;
Cause cause = Cause::NONE;
uint8_t lastFault = 0;

// Valores en centésimas para evitar deriva de flotantes
int32_t spC = 2000, ofsC = 0;
constexpr int32_t SP_MIN = 500, SP_MAX = 4000, OFS_MIN = -200, OFS_MAX = 200;
constexpr int32_t STEP_SP = 5, STEP_OFS = 1;

float pvRaw = 20.0f;
bool motor = true, bomba = true, peltier = false;   // simulados por ahora
float ssr[3] = {1, 0.4, 0};

float pvCorr() { return pvRaw + ofsC / 100.0f; }

void saveParams() { prefs.putInt("sp", spC); prefs.putInt("ofs", ofsC); }

void raiseAlarm(Cause c) {
  state = State::ALARM;
  cause = c;
  Serial.printf("ALARMA causa=%d fault=0x%02X\n", (int)c, lastFault);
}

// ---------------- FSM ----------------
void updateFSM() {
  int dir = (int)(btnUp.pressedEvent || btnUp.repeatEvent) -
            (int)(btnDown.pressedEvent || btnDown.repeatEvent);
  switch (state) {
    case State::MONITOR:
      if (btnSet.pressedEvent)      state = State::SETPOINT;
      else if (btnCal.longEvent)    state = State::CALIB;
      break;
    case State::SETPOINT:
      if (dir) spC = constrain(spC + dir * STEP_SP, SP_MIN, SP_MAX);
      if (btnSet.pressedEvent) { saveParams(); state = State::MONITOR; }
      break;
    case State::CALIB:
      if (dir) ofsC = constrain(ofsC + dir * STEP_OFS, OFS_MIN, OFS_MAX);
      // Salir con pulso corto; ignora el release de la pulsación larga que nos trajo aquí
      if (btnCal.releasedEvent && !btnCal.longFired) { saveParams(); state = State::MONITOR; }
      break;
    case State::ALARM:
      break;   // solo reinicio físico
  }
}

// ---------------- Sensor ----------------
void readSensor(uint32_t now) {
  static uint32_t t = 0;
  if (now - t < 500) return;
  t = now;
#if USE_SENSOR
  float tc = rtd->temperature(RNOM, RREF);   // bloquea ~75 ms (se moverá a una tarea del Core 1)
  uint8_t f = rtd->readFault();
  if (f) {
    lastFault = f;
    rtd->clearFault();
    if (state != State::ALARM) raiseAlarm(Cause::SENSOR);
  } else {
    pvRaw = tc;
  }
#else
  pvRaw += random(-5, 6) * 0.002f;
#endif
  Serial.printf("PV raw=%.3f corr=%.3f SP=%.2f\n", pvRaw, pvCorr(), spC / 100.0f);
}

// ---------------- GUI ----------------
void drawUI() {
  const bool alarm = (state == State::ALARM);
  const uint16_t bg = alarm ? TFT_MAROON : TFT_BLACK;
  const uint16_t line = alarm ? TFT_RED : TFT_DARKGREY;
  const float pv = pvCorr(), sp = spC / 100.0f;
  char buf[24];

  spr.fillSprite(bg);
  spr.drawRect(0, 0, VW, VH, line);
  spr.drawFastVLine(165, 0, 82, line);
  spr.drawFastHLine(165, 38, VW - 165, line);
  spr.drawFastHLine(0, 82, VW, line);

  // PV
  spr.setTextColor(TFT_LIGHTGREY, bg);
  spr.drawString("PV  C", 6, 4, 2);
  bool estable = fabs(pv - sp) < 0.05f;
  spr.setTextColor(alarm ? TFT_WHITE : (estable ? TFT_GREEN : TFT_ORANGE), bg);
  spr.setFreeFont(&FreeSansBold24pt7b);
  spr.setTextDatum(MC_DATUM);
  if (alarm && cause == Cause::SENSOR) spr.drawString("--.--", 82, 50);
  else                                 spr.drawFloat(pv, 2, 82, 50);
  spr.setTextDatum(TL_DATUM);

  // SP (parpadea al editar)
  bool blinkOn = ((millis() / 400) % 2) == 0;
  spr.setTextColor(TFT_LIGHTGREY, bg);
  spr.drawString("SP", 172, 4, 2);
  if (state == State::SETPOINT && !blinkOn) spr.setTextColor(TFT_DARKGREY, bg);
  else                                      spr.setTextColor(TFT_CYAN, bg);
  spr.drawFloat(sp, 2, 172, 18, 4);

  // Indicadores M, B, P y 3 SSR
  const char* lbl[3] = {"M", "B", "P"};
  bool st[3] = {motor, bomba, peltier};
  for (int i = 0; i < 3; i++) {
    int x = 172 + i * 24;
    spr.drawRect(x, 44, 20, 16, TFT_WHITE);
    if (st[i]) spr.fillRect(x + 1, 45, 18, 14, TFT_GREEN);
    spr.setTextColor(st[i] ? TFT_BLACK : TFT_WHITE, st[i] ? TFT_GREEN : bg);
    spr.drawString(lbl[i], x + 6, 45, 2);
  }
  for (int i = 0; i < 3; i++) {
    int x = 172 + i * 24;
    spr.drawRect(x, 64, 20, 14, TFT_ORANGE);
    spr.fillRect(x + 1, 65, (int)(18 * ssr[i]), 12, TFT_ORANGE);
  }

  // Franja inferior
  const char* names[] = {"MONITOR", "SETPOINT", "CALIB", "ALARMA"};
  spr.setTextColor(alarm ? TFT_YELLOW : TFT_WHITE, bg);
  spr.drawString(names[(int)state], 6, 86, 2);

  spr.setTextColor(TFT_WHITE, bg);
  if (state == State::CALIB) {
    snprintf(buf, sizeof(buf), "OFS %+.2f", ofsC / 100.0f);
    spr.drawString(buf, 110, 86, 2);
  } else if (alarm) {
    if (cause == Cause::SENSOR) snprintf(buf, sizeof(buf), "SENSOR 0x%02X", lastFault);
    else if (cause == Cause::OVERCURRENT) snprintf(buf, sizeof(buf), "SOBRECORRIENTE");
    else snprintf(buf, sizeof(buf), "MANUAL");
    spr.drawString(buf, 100, 86, 2);
  } else {
    spr.drawRect(110, 87, 100, 10, TFT_WHITE);
    spr.fillRect(111, 88, 72, 8, TFT_ORANGE);   // potencia simulada
  }
  spr.setTextColor(alarm ? TFT_RED : TFT_GREEN, bg);
  spr.drawString(alarm ? "ERR" : "OK", 235, 86, 2);
}

// ---------------- Arduino ----------------
void setup() {
  pinMode(PIN_MAX_CS, OUTPUT); digitalWrite(PIN_MAX_CS, HIGH);
  pinMode(PIN_SD_CS, OUTPUT);  digitalWrite(PIN_SD_CS, HIGH);
  btnUp.begin(); btnDown.begin(); btnCal.begin(); btnSet.begin();

  Serial.begin(115200);
  delay(1500);
  Serial.println("Arrancando...");

  tft.init();
  tft.setRotation(3);
  tft.fillScreen(TFT_BLACK);
  if (!spr.createSprite(VW, VH)) Serial.println("ERROR: sin RAM para sprite");

  prefs.begin("bano", false);
  spC  = constrain(prefs.getInt("sp", 2000), SP_MIN, SP_MAX);
  ofsC = constrain(prefs.getInt("ofs", 0), OFS_MIN, OFS_MAX);

#if USE_SENSOR
  rtd = new Adafruit_MAX31865(PIN_MAX_CS, &tft.getSPIinstance());   // bus compartido
  if (!rtd->begin(MAX31865_3WIRE)) Serial.println("ERROR: MAX31865 begin");
  // En el laboratorio con PT100 de 4 hilos: MAX31865_4WIRE
#endif
  Serial.println("Comandos: 'a' = forzar alarma de prueba");
}

void loop() {
  uint32_t now = millis();
  btnUp.update(now); btnDown.update(now); btnCal.update(now); btnSet.update(now);

  if (Serial.available() && Serial.read() == 'a' && state != State::ALARM) raiseAlarm(Cause::MANUAL);

  updateFSM();
  readSensor(now);

  static uint32_t tDraw = 0;
  if (now - tDraw >= 100) {
    tDraw = now;
    drawUI();
    spr.pushSprite(VX, VY);
  }
}