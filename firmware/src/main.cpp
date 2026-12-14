// =====================================================================
//  main.cpp  -  FASE 3: PRUEBA DE ENFRIAMIENTO (motor + bomba + Peltier)
//  Bano termico CENAME | ESP32-S3-WROOM-1U-N8 | Arduino core 2.0.x
//  (platform = espressif32@6.9.0)
//
//  Uso:
//    SET      -> inicia la prueba / la detiene (sin limite de tiempo)
//    ARR/ABJ  -> cambia entre vista principal y vista de detalle
//    CAL 3 s  -> reconoce una alarma (solo firmware de pruebas)
//
//  Secuencia de arranque (la ejecuta el Core 1):
//    t=0 s  Rele 40A (motor agitador)
//    t=2 s  Bomba 12 V
//    t=10 s Peltier al 100 %
//  Secuencia de parada: Peltier OFF de inmediato; bomba y motor siguen
//  15 s mas y luego se apagan.
//
//  Este firmware NUNCA activa los SSR de las resistencias. Si un sensor
//  ACS758 detecta corriente en alguna resistencia, se corta todo.
//
//  Seguridad en el Core 1 (independiente de pantalla y botones):
//    - Corriente en resistencias con SSR apagado -> alarma (SSR en corto)
//    - Sobrecorriente o sensor ACS758 fuera de rango -> alarma
//    - PT100 sin lectura o con falla con la Peltier activa -> alarma
//    - Agua por debajo de T_MIN_C -> la Peltier se apaga (parada normal)

// =====================================================================
#include <Arduino.h>
#include <TFT_eSPI.h>
#include <Adafruit_MAX31865.h>
#include <Preferences.h>
#include <math.h>

// ------------------------- Pines (esquematico) -------------------------
constexpr uint8_t PIN_RELE    = 35;            // Rele 40A: motor + fase hacia los SSR
constexpr uint8_t PIN_SSR[3]  = {36, 37, 38};  // SSR R I, R II, R III (siempre LOW aqui)
constexpr uint8_t PIN_PELT    = 39;            // Peltier (PWM)
constexpr uint8_t PIN_BOMBA   = 40;            // Bomba 12 V
constexpr uint8_t PIN_ISEN[3] = {4, 5, 6};     // ACS758 de R I, R II, R III (ADC1)
constexpr uint8_t PIN_LED_V = 48, PIN_LED_R = 47, PIN_BUZ = 42;
constexpr uint8_t PIN_UP = 15, PIN_DOWN = 16, PIN_CAL = 17, PIN_SET = 18;
constexpr uint8_t PIN_MAX_CS = 10, PIN_SD_CS = 14;

// ------------------------- PT100 / MAX31865 -------------------------
constexpr float RREF = 430.0f;   // USA el mismo valor que ya validaste (431 -> 430, 401 -> 400)
constexpr float RNOM = 100.0f;   // PT100
constexpr max31865_numwires_t RTD_WIRES = MAX31865_4WIRE;  // PT100 4 hilos del laboratorio
                                                           // (MAX31865_3WIRE para la sonda de casa)

// ------------------------- Parametros de la prueba -------------------------
constexpr uint32_t T_MOTOR_PRE_MS = 2000;   // motor antes de la bomba
constexpr uint32_t T_BOMBA_PRE_MS = 8000;   // bomba antes de la Peltier
constexpr uint32_t T_POST_MS      = 15000;  // bomba y motor siguen tras apagar la Peltier
constexpr uint8_t  PELT_PCT       = 100;    // potencia de la Peltier durante la prueba
constexpr float    T_MIN_C        = 5.0f;   // agua por debajo -> Peltier OFF (evita hielo)
constexpr uint32_t T_STALE_MS     = 5000;   // lectura del PT100 mas vieja que esto -> alarma
constexpr float    MASA_KG        = 70.0f;  // 70 L de agua
constexpr float    CP_J_KGK       = 4186.0f;

// ------------------------- Sensores de corriente (validados en Fase 2) -------------------------
constexpr float    VDDA_V     = 3.26f;                    // medido
constexpr float    SENS_MV_A  = 20.0f * VDDA_V / 5.0f;    // ACS758LCB-100B, ratiometrico
constexpr float    F_RED      = 60.0f;
// Limites por canal (~1.25 x nominal): R I grande 6.87 A, R II mediana 4.58 A, R III pequena 0.93 A
constexpr float    I_MAX_A[3] = {8.6f, 5.7f, 1.5f};
constexpr float    I_FUGA_A   = 0.4f;   // < 0.93 A para detectar tambien un SSR en corto en R III
constexpr uint32_t GRACE_MS   = 600;
constexpr uint8_t  N_PERSIST  = 3;      // 3 ventanas (600 ms) para confirmar una falla
constexpr int      VDC_MIN_MV = 300, VDC_MAX_MV = 2900;
constexpr int      CLIP_LO_MV = 30,  CLIP_HI_MV = 3050;
constexpr uint32_t N_WIN = 200;         // 200 muestras a 1 kHz = 12 ciclos de 60 Hz

// PWM (API del core 2.0.x)
constexpr uint8_t  PELT_CH = 0, BUZ_CH = 2;
constexpr uint32_t PELT_HZ = 20000;
constexpr uint8_t  PELT_BITS = 10;
constexpr uint32_t PELT_MAX = (1u << PELT_BITS) - 1;   // el core 2.0.x lo convierte en 100 % real

// ------------------------- Pantalla -------------------------
constexpr int VW = 272, VH = 100, SCREEN_W = 320, SCREEN_H = 240;
constexpr int VX = (SCREEN_W - VW) / 2;
constexpr int VY = SCREEN_H - VH - 4;
TFT_eSPI tft;
TFT_eSprite spr(&tft);
Adafruit_MAX31865* rtd = nullptr;
SemaphoreHandle_t spiMutex = nullptr;   // bus SPI compartido: TFT + MAX31865
Preferences prefs;
const char* RN[3] = {"R I", "R II", "R III"};

// ------------------------- Estado compartido entre tareas -------------------------
enum class Phase : uint8_t { IDLE, ARRANQUE, ENFRIANDO, PARADA };
enum class AlarmCause : uint8_t { NONE, OVERCURRENT, SSR_SHORT, RELAY_STUCK, ISENS_FAULT, TEMP_SENSOR };
enum class StopReason : uint8_t { NONE, LOW_TEMP };

struct Shared {
  bool runReq = false;                       // UI -> Core 1
  Phase phase = Phase::IDLE;                 // Core 1 -> UI
  uint32_t phaseAt = 0;
  bool rele = false, bomba = false;
  uint8_t pelt = 0;
  float i60[3] = {0, 0, 0};
  bool vOk[3] = {true, true, true};
  AlarmCause alarm = AlarmCause::NONE;
  uint8_t alarmCh = 0;
  StopReason stop = StopReason::NONE;
  float pv = NAN;                            // tarea de temperatura -> todos
  uint8_t rtdFault = 0;
  uint32_t tempAt = 0;
  bool tempValid = false;
};

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
Shared g;
float gNoise[3] = {0, 0, 0};   // cero de los ACS758 capturado en la Fase 2
int32_t ofsC = 0;              // offset de calibracion del PT100 (centesimas de grado)

static Shared snap() { portENTER_CRITICAL(&mux); Shared s = g; portEXIT_CRITICAL(&mux); return s; }

static float cosT[N_WIN], sinT[N_WIN];
static void initTables() {
  for (uint32_t n = 0; n < N_WIN; n++) {
    const double ph = 2.0 * M_PI * F_RED * n / 1000.0;
    cosT[n] = (float)cos(ph);
    sinT[n] = (float)sin(ph);
  }
}

static float corrI(float raw, float noise) {
  float d = raw * raw - noise * noise;
  return d > 0 ? sqrtf(d) : 0.0f;
}

static void allOutputsOffHW() {
  ledcWrite(PELT_CH, 0);
  digitalWrite(PIN_BOMBA, LOW);
  digitalWrite(PIN_RELE, LOW);
  for (int k = 0; k < 3; k++) digitalWrite(PIN_SSR[k], LOW);
}

// =====================================================================
//  CORE 1: secuencia de potencia y seguridad (1 kHz)
// =====================================================================
static void powerTask(void*) {
  int64_t sum[3];
  double sc[3], ss[3];
  int clipN[3];
  uint8_t cntOver[3] = {0, 0, 0}, cntLeak[3] = {0, 0, 0}, cntSens[3] = {0, 0, 0};
  uint32_t n = 0;
  auto resetAcc = [&]() {
    for (int k = 0; k < 3; k++) { sum[k] = 0; sc[k] = 0; ss[k] = 0; clipN[k] = 0; }
    n = 0;
  };
  resetAcc();

  bool oRele = false, oBomba = false;
  uint8_t oPelt = 0;
  uint32_t tChange = millis();
  Phase ph = Phase::IDLE;
  uint32_t tPh = millis();
  TickType_t last = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1));
    const uint32_t now = millis();

    // 1) Muestreo de los ACS758
    for (int k = 0; k < 3; k++) {
      int mv = analogReadMilliVolts(PIN_ISEN[k]);
      sum[k] += mv;
      sc[k] += (double)mv * cosT[n];
      ss[k] += (double)mv * sinT[n];
      if (mv < CLIP_LO_MV || mv > CLIP_HI_MV) clipN[k]++;
    }
    n++;

    // 2) Copia del estado compartido
    portENTER_CRITICAL(&mux);
    const bool run = g.runReq;
    const AlarmCause alarm = g.alarm;
    const float pv = g.pv;
    const bool tValid = g.tempValid;
    const uint32_t tAt = g.tempAt;
    const uint8_t rFault = g.rtdFault;
    float noise[3];
    for (int k = 0; k < 3; k++) noise[k] = gNoise[k];
    portEXIT_CRITICAL(&mux);

    AlarmCause newAlarm = AlarmCause::NONE;
    uint8_t ach = 0;
    StopReason stop = StopReason::NONE;

    // 3) Secuenciador
    if (alarm != AlarmCause::NONE) {
      ph = Phase::IDLE;
    } else {
      switch (ph) {
        case Phase::IDLE:
          if (run) { ph = Phase::ARRANQUE; tPh = now; }
          break;
        case Phase::ARRANQUE:
          if (!run) { ph = Phase::PARADA; tPh = now; }
          else if (now - tPh >= T_MOTOR_PRE_MS + T_BOMBA_PRE_MS) { ph = Phase::ENFRIANDO; tPh = now; }
          break;
        case Phase::ENFRIANDO:
          if (!run) { ph = Phase::PARADA; tPh = now; }
          break;
        case Phase::PARADA:
          if (now - tPh >= T_POST_MS) { ph = Phase::IDLE; tPh = now; }
          break;
      }
      // Con la Peltier activa la temperatura debe estar vigilada
      if (ph == Phase::ENFRIANDO) {
        if (!tValid || (now - tAt) > T_STALE_MS || rFault) {
          newAlarm = AlarmCause::TEMP_SENSOR;
        } else if (pv < T_MIN_C) {
          ph = Phase::PARADA; tPh = now; stop = StopReason::LOW_TEMP;
        }
      }
    }

    bool wRele  = (ph != Phase::IDLE);
    bool wBomba = (ph == Phase::ARRANQUE && (now - tPh) >= T_MOTOR_PRE_MS) ||
                  ph == Phase::ENFRIANDO || ph == Phase::PARADA;
    uint8_t wPelt = (ph == Phase::ENFRIANDO) ? PELT_PCT : 0;
    if (newAlarm != AlarmCause::NONE) { wRele = wBomba = false; wPelt = 0; ph = Phase::IDLE; }

    // 4) Aplicar salidas (Peltier primero al apagar)
    if (wPelt != oPelt)   { ledcWrite(PELT_CH, (uint32_t)wPelt * PELT_MAX / 100); oPelt = wPelt; }
    if (wBomba != oBomba) { digitalWrite(PIN_BOMBA, wBomba); oBomba = wBomba; }
    if (wRele != oRele)   { digitalWrite(PIN_RELE, wRele); oRele = wRele; tChange = now; }

    // 5) Fin de ventana: corriente de 60 Hz y verificacion
    bool winDone = false;
    float i60[3] = {0, 0, 0};
    bool vOk[3] = {true, true, true};
    if (n >= N_WIN) {
      winDone = true;
      const bool quiet = (now - tChange) > GRACE_MS;
      for (int k = 0; k < 3; k++) {
        const double mean = (double)sum[k] / n;
        const double a60 = 2.0 * sc[k] / n, b60 = 2.0 * ss[k] / n;
        const float raw = (float)(sqrt(a60 * a60 + b60 * b60) / M_SQRT2 / SENS_MV_A);
        i60[k] = corrI(raw, noise[k]);
        vOk[k] = mean > VDC_MIN_MV && mean < VDC_MAX_MV;
        const bool clip = clipN[k] >= 3;

        const bool sensBad = !vOk[k] && oRele;
        const bool over    = vOk[k] && (clip || raw > I_MAX_A[k]);
        const bool leak    = vOk[k] && quiet && i60[k] > I_FUGA_A;   // los SSR nunca se activan aqui
        cntSens[k] = sensBad ? cntSens[k] + 1 : 0;
        cntOver[k] = over    ? cntOver[k] + 1 : 0;
        cntLeak[k] = leak    ? cntLeak[k] + 1 : 0;

        if (newAlarm != AlarmCause::NONE) continue;
        if (cntSens[k] >= N_PERSIST)      { newAlarm = AlarmCause::ISENS_FAULT; ach = k; }
        else if (cntOver[k] >= N_PERSIST) { newAlarm = AlarmCause::OVERCURRENT; ach = k; }
        else if (cntLeak[k] >= N_PERSIST) {
          newAlarm = oRele ? AlarmCause::SSR_SHORT : AlarmCause::RELAY_STUCK;
          ach = k;
        }
      }
      resetAcc();
    }

    if (newAlarm != AlarmCause::NONE) {
      allOutputsOffHW();
      oRele = oBomba = false; oPelt = 0;
      ph = Phase::IDLE; tPh = now;
      for (int k = 0; k < 3; k++) { cntSens[k] = 0; cntOver[k] = 0; cntLeak[k] = 0; }
    }

    // 6) Publicar estado
    portENTER_CRITICAL(&mux);
    g.phase = ph; g.phaseAt = tPh;
    g.rele = oRele; g.bomba = oBomba; g.pelt = oPelt;
    if (winDone) for (int k = 0; k < 3; k++) { g.i60[k] = i60[k]; g.vOk[k] = vOk[k]; }
    if (newAlarm != AlarmCause::NONE && g.alarm == AlarmCause::NONE) { g.alarm = newAlarm; g.alarmCh = ach; }
    if (newAlarm != AlarmCause::NONE || stop != StopReason::NONE) g.runReq = false;
    if (stop != StopReason::NONE) g.stop = stop;
    portEXIT_CRITICAL(&mux);
  }
}

// =====================================================================
//  CORE 0: lectura del PT100 (bus SPI protegido con mutex)
// =====================================================================
static void tempTask(void*) {
  uint8_t badCount = 0;
  for (;;) {
    float t = NAN;
    uint8_t f = 0;
    if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
      t = rtd->temperature(RNOM, RREF);   // ~75 ms (bias + conversion)
      f = rtd->readFault();
      if (f) rtd->clearFault();
      xSemaphoreGive(spiMutex);
    } else {
      f = 0xFF;                           // no se pudo usar el bus
    }

    portENTER_CRITICAL(&mux);
    if (f || isnan(t)) {
      if (badCount < 255) badCount++;
      if (badCount >= 3) g.rtdFault = f ? f : 0xFE;   // 3 fallas seguidas para confirmar
    } else {
      badCount = 0;
      g.rtdFault = 0;
      g.pv = t + ofsC / 100.0f;
      g.tempAt = millis();
      g.tempValid = true;
    }
    portEXIT_CRITICAL(&mux);

    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

// =====================================================================
//  UI: botones, registro de la curva, pantalla
// =====================================================================
constexpr uint32_t DEBOUNCE_MS = 30, LONG_MS = 3000;

struct Button {
  uint8_t pin;
  bool stable = false, lastRaw = false, longFired = false;
  uint32_t tChange = 0, tPress = 0;
  bool pressedEvent = false, longEvent = false;
  explicit Button(uint8_t p) : pin(p) {}
  void begin() { pinMode(pin, INPUT_PULLUP); }
  void update(uint32_t now) {
    pressedEvent = longEvent = false;
    bool raw = (digitalRead(pin) == LOW);
    if (raw != lastRaw) { lastRaw = raw; tChange = now; }
    if ((now - tChange) >= DEBOUNCE_MS && raw != stable) {
      stable = raw;
      if (stable) { pressedEvent = true; tPress = now; longFired = false; }
    }
    if (stable && !longFired && (now - tPress) >= LONG_MS) { longFired = true; longEvent = true; }
  }
};
Button btnUp(PIN_UP), btnDown(PIN_DOWN), btnCal(PIN_CAL), btnSet(PIN_SET);

// Registro de la curva de enfriamiento: 1 muestra/s, ultimos 10 min
constexpr int BUF_N = 600;
float buf[BUF_N];
int bufCount = 0, bufHead = 0;
bool testActive = false, testDone = false;
uint32_t t0 = 0, tEnd = 0;
float T0 = NAN, Tmin = NAN;

static void bufPush(float v) {
  buf[bufHead] = v;
  bufHead = (bufHead + 1) % BUF_N;
  if (bufCount < BUF_N) bufCount++;
}

// Pendiente (C/s) por minimos cuadrados sobre las ultimas n muestras
static float slopePerS(int n) {
  if (n > bufCount) n = bufCount;
  if (n < 30) return NAN;
  double sx = 0, sy = 0, sxx = 0, sxy = 0;
  for (int i = 0; i < n; i++) {
    const int idx = (bufHead - n + i + BUF_N) % BUF_N;
    const double x = i, y = buf[idx];
    sx += x; sy += y; sxx += x * x; sxy += x * y;
  }
  const double den = n * sxx - sx * sx;
  return den > 0 ? (float)((n * sxy - sx * sy) / den) : NAN;
}

bool detail = false;
char noticeTxt[40] = "";
uint32_t noticeUntil = 0, beepUntil = 0;

static void showNotice(const char* t) {
  strncpy(noticeTxt, t, sizeof(noticeTxt) - 1);
  noticeTxt[sizeof(noticeTxt) - 1] = 0;
  noticeUntil = millis() + 3000;
}

static void setRun(bool r) { portENTER_CRITICAL(&mux); g.runReq = r; portEXIT_CRITICAL(&mux); }

static bool tempOk(const Shared& s, uint32_t now) {
  return s.tempValid && !s.rtdFault && (now - s.tempAt) < T_STALE_MS;
}

static void fmtTime(char* b, size_t n, uint32_t ms) {
  uint32_t s = ms / 1000;
  snprintf(b, n, "%02u:%02u:%02u", (unsigned)(s / 3600), (unsigned)((s / 60) % 60), (unsigned)(s % 60));
}

static const char* phaseName(Phase p) {
  switch (p) {
    case Phase::ARRANQUE:  return "ARRANQUE";
    case Phase::ENFRIANDO: return "ENFRIANDO";
    case Phase::PARADA:    return "PARADA";
    default:               return "DETENIDO";
  }
}
static uint16_t phaseColor(Phase p) {
  switch (p) {
    case Phase::ARRANQUE:  return TFT_YELLOW;
    case Phase::ENFRIANDO: return TFT_CYAN;
    case Phase::PARADA:    return TFT_ORANGE;
    default:               return TFT_LIGHTGREY;
  }
}

// ------------------------- Dibujo -------------------------
static void footer(const Shared& s, const char* hint) {
  spr.drawFastHLine(0, 82, VW, TFT_DARKGREY);
  if (millis() < noticeUntil) {
    spr.setTextColor(TFT_YELLOW, TFT_BLACK);
    spr.drawString(noticeTxt, 6, 86, 2);
    return;
  }
  const char* lbl[3] = {"M", "B", "P"};
  const bool st[3] = {s.rele, s.bomba, s.pelt > 0};
  for (int i = 0; i < 3; i++) {
    const int x = 6 + i * 22;
    const uint16_t fill = (i == 2) ? TFT_CYAN : TFT_GREEN;
    spr.drawRect(x, 85, 18, 14, TFT_WHITE);
    if (st[i]) spr.fillRect(x + 1, 86, 16, 12, fill);
    spr.setTextColor(st[i] ? TFT_BLACK : TFT_WHITE, st[i] ? fill : TFT_BLACK);
    spr.drawString(lbl[i], x + 5, 85, 2);
  }
  spr.setTextDatum(TR_DATUM);
  spr.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  spr.drawString(hint, VW - 4, 89, 1);
  spr.setTextDatum(TL_DATUM);
}

static void drawMainView(const Shared& s, uint32_t now) {
  char b[32];
  spr.drawFastVLine(150, 0, 82, TFT_DARKGREY);

  // PV
  spr.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  spr.drawString("PV", 6, 4, 2);
  spr.drawCircle(27, 7, 2, TFT_LIGHTGREY);
  spr.drawString("C", 31, 4, 2);
  const bool ok = tempOk(s, now);
  spr.setTextColor(!ok ? TFT_RED : (s.phase == Phase::ENFRIANDO ? TFT_CYAN : TFT_WHITE), TFT_BLACK);
  spr.setFreeFont(&FreeSansBold24pt7b);
  spr.setTextDatum(MC_DATUM);
  if (ok) spr.drawFloat(s.pv, 2, 75, 50);
  else    spr.drawString("--.--", 75, 50);
  spr.setTextDatum(TL_DATUM);
  spr.setTextFont(2);   // quita la fuente libre para el resto del dibujo

  // Columna derecha
  spr.setTextColor(phaseColor(s.phase), TFT_BLACK);
  spr.drawString(phaseName(s.phase), 156, 2, 2);

  spr.setTextColor(TFT_WHITE, TFT_BLACK);
  if (s.phase == Phase::ARRANQUE) {
    const uint32_t el = now - s.phaseAt, tot = T_MOTOR_PRE_MS + T_BOMBA_PRE_MS;
    snprintf(b, sizeof(b), "Peltier en %us", (unsigned)((tot > el ? tot - el : 0) / 1000 + 1));
  } else if (s.phase == Phase::PARADA) {
    const uint32_t el = now - s.phaseAt;
    snprintf(b, sizeof(b), "Bomba off %us", (unsigned)((T_POST_MS > el ? T_POST_MS - el : 0) / 1000 + 1));
  } else if (testActive || testDone) {
    char tb[12];
    fmtTime(tb, sizeof(tb), (testActive ? now : tEnd) - t0);
    snprintf(b, sizeof(b), "t %s", tb);
  } else {
    snprintf(b, sizeof(b), "t --:--:--");
  }
  spr.drawString(b, 156, 18, 2);

  if ((testActive || testDone) && ok) snprintf(b, sizeof(b), "dT %+.2f C", s.pv - T0);
  else                                snprintf(b, sizeof(b), "dT --");
  spr.drawString(b, 156, 34, 2);

  const float sl = slopePerS(BUF_N);
  if (isnan(sl)) {
    spr.drawString("v  -- C/h", 156, 50, 2);
    spr.drawString("Pn -- W", 156, 66, 2);
  } else {
    snprintf(b, sizeof(b), "v %+.2f C/h", sl * 3600.0f);
    spr.setTextColor(sl < 0 ? TFT_CYAN : TFT_ORANGE, TFT_BLACK);
    spr.drawString(b, 156, 50, 2);
    snprintf(b, sizeof(b), "Pn %.0f W", -sl * MASA_KG * CP_J_KGK);
    spr.setTextColor(TFT_WHITE, TFT_BLACK);
    spr.drawString(b, 156, 66, 2);
  }

  footer(s, s.phase == Phase::IDLE ? "SET inicia  ARR/ABJ vista" : "SET detiene  ARR/ABJ vista");
}

static void drawDetailView(const Shared& s, uint32_t now) {
  char b[48];
  spr.setTextColor(TFT_WHITE, TFT_BLACK);
  if (testActive || testDone) snprintf(b, sizeof(b), "T ini %.2f   T min %.2f", T0, Tmin);
  else                        snprintf(b, sizeof(b), "T ini --   T min --");
  spr.drawString(b, 6, 2, 2);

  const float s2 = slopePerS(120), s10 = slopePerS(BUF_N);
  char a2[10], a10[10];
  if (isnan(s2))  snprintf(a2, sizeof(a2), "--");  else snprintf(a2, sizeof(a2), "%+.2f", s2 * 3600.0f);
  if (isnan(s10)) snprintf(a10, sizeof(a10), "--"); else snprintf(a10, sizeof(a10), "%+.2f", s10 * 3600.0f);
  snprintf(b, sizeof(b), "v2m %s  v10m %s C/h", a2, a10);
  spr.drawString(b, 6, 18, 2);

  snprintf(b, sizeof(b), "I60 %.2f / %.2f / %.2f A", s.i60[0], s.i60[1], s.i60[2]);
  const bool anyI = s.i60[0] > 0.2f || s.i60[1] > 0.2f || s.i60[2] > 0.2f;
  spr.setTextColor(anyI ? TFT_ORANGE : TFT_WHITE, TFT_BLACK);
  spr.drawString(b, 6, 34, 2);

  snprintf(b, sizeof(b), "Pelt %u%%  RTD 0x%02X  n=%d", (unsigned)s.pelt, s.rtdFault, bufCount);
  spr.setTextColor(TFT_WHITE, TFT_BLACK);
  spr.drawString(b, 6, 50, 2);

  spr.setTextColor(TFT_DARKGREY, TFT_BLACK);
  spr.drawString("Pn = m*c*dT/dt (70 L)  v10m = ultimos 10 min", 6, 68, 1);
  (void)now;
  footer(s, "ARR/ABJ vista");
}

static void drawAlarm(const Shared& s) {
  const uint16_t bg = TFT_MAROON;
  char l1[40];
  const char* l2 = "";
  switch (s.alarm) {
    case AlarmCause::OVERCURRENT:  snprintf(l1, sizeof(l1), "SOBRECORRIENTE %s", RN[s.alarmCh]); l2 = "Revise carga, cableado y SSR"; break;
    case AlarmCause::SSR_SHORT:    snprintf(l1, sizeof(l1), "%s: I con SSR OFF", RN[s.alarmCh]); l2 = "Posible SSR en corto. Rele abierto."; break;
    case AlarmCause::RELAY_STUCK:  snprintf(l1, sizeof(l1), "%s: I con RELE OFF", RN[s.alarmCh]); l2 = "Rele pegado? DESCONECTE LA RED"; break;
    case AlarmCause::ISENS_FAULT:  snprintf(l1, sizeof(l1), "Sensor %s fuera rango", RN[s.alarmCh]); l2 = "Revise VDDA, DB15 y ACS758"; break;
    case AlarmCause::TEMP_SENSOR:  snprintf(l1, sizeof(l1), "PT100 sin lectura 0x%02X", s.rtdFault); l2 = "Revise sonda, jumpers y MAX31865"; break;
    default:                       snprintf(l1, sizeof(l1), "ALARMA"); break;
  }
  spr.fillSprite(bg);
  spr.drawRect(0, 0, VW, VH, TFT_RED);
  spr.setTextColor(TFT_YELLOW, bg);
  spr.drawString("ALARMA - SALIDAS OFF", 6, 4, 4);
  spr.setTextColor(TFT_WHITE, bg);
  spr.drawString(l1, 6, 38, 2);
  spr.drawString(l2, 6, 60, 1);
  spr.drawFastHLine(0, 82, VW, TFT_RED);
  spr.setTextColor(TFT_YELLOW, bg);
  spr.drawString("ALARMA", 6, 86, 2);
  spr.setTextDatum(TR_DATUM);
  spr.setTextColor(TFT_LIGHTGREY, bg);
  spr.drawString("Mantener CAL 3 s: reconocer", VW - 4, 89, 1);
  spr.setTextDatum(TL_DATUM);
}

static void drawUI(const Shared& s, uint32_t now) {
  if (s.alarm != AlarmCause::NONE) { drawAlarm(s); return; }
  spr.fillSprite(TFT_BLACK);
  spr.drawRect(0, 0, VW, VH, TFT_DARKGREY);
  if (detail) drawDetailView(s, now);
  else        drawMainView(s, now);
}

static void updateSignals(const Shared& s, uint32_t now) {
  const bool alarm = s.alarm != AlarmCause::NONE;
  const bool running = s.phase != Phase::IDLE;
  digitalWrite(PIN_LED_R, alarm ? HIGH : LOW);
  digitalWrite(PIN_LED_V, alarm ? LOW : (running ? ((now / 500) % 2 ? HIGH : LOW) : HIGH));
  uint32_t f = 0;
  if (alarm) f = ((now / 500) % 2) ? 0 : 2500;
  else if (now < beepUntil) f = 3000;
  static uint32_t lastF = 1;
  if (f != lastF) { ledcWriteTone(BUZ_CH, f); lastF = f; }
}

// =====================================================================
void setup() {
  // 1) Salidas de potencia en estado seguro antes que nada
  const uint8_t outs[] = {PIN_RELE, PIN_SSR[0], PIN_SSR[1], PIN_SSR[2], PIN_BOMBA};
  for (uint8_t p : outs) { digitalWrite(p, LOW); pinMode(p, OUTPUT); }
  ledcSetup(PELT_CH, PELT_HZ, PELT_BITS);
  ledcAttachPin(PIN_PELT, PELT_CH);
  ledcWrite(PELT_CH, 0);

  // 2) CS del bus SPI inactivos, LEDs, buzzer y botones
  digitalWrite(PIN_MAX_CS, HIGH); pinMode(PIN_MAX_CS, OUTPUT);
  digitalWrite(PIN_SD_CS, HIGH);  pinMode(PIN_SD_CS, OUTPUT);
  pinMode(PIN_LED_V, OUTPUT); pinMode(PIN_LED_R, OUTPUT);
  ledcSetup(BUZ_CH, 2000, 8);
  ledcAttachPin(PIN_BUZ, BUZ_CH);
  ledcWrite(BUZ_CH, 0);
  btnUp.begin(); btnDown.begin(); btnCal.begin(); btnSet.begin();

  // 3) ADC de los ACS758
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  Serial.begin(115200);
  delay(1000);
  Serial.println("Fase 3 - Prueba de enfriamiento");

  tft.init();
  tft.setRotation(3);
  tft.fillScreen(TFT_BLACK);
  if (!spr.createSprite(VW, VH)) Serial.println("ERROR: sin RAM para sprite");

  // 4) Parametros guardados: cero de los ACS758 (Fase 2) y offset del PT100
  prefs.begin("pruebas3", true);
  for (int k = 0; k < 3; k++) { char key[3] = {'n', (char)('0' + k), 0}; gNoise[k] = prefs.getFloat(key, 0.0f); }
  prefs.end();
  prefs.begin("bano", true);
  ofsC = prefs.getInt("ofs", 0);
  prefs.end();
  Serial.printf("Cero ACS758: %.3f %.3f %.3f A | offset PT100: %+.2f C\n",
                gNoise[0], gNoise[1], gNoise[2], ofsC / 100.0f);

  // 5) MAX31865 en el mismo bus que la pantalla
  rtd = new Adafruit_MAX31865(PIN_MAX_CS, &tft.getSPIinstance());
  if (!rtd->begin(RTD_WIRES)) Serial.println("ERROR: MAX31865 begin");

  // 6) Tareas
  spiMutex = xSemaphoreCreateMutex();
  initTables();
  xTaskCreatePinnedToCore(powerTask, "power", 4096, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(tempTask,  "temp",  4096, nullptr, 2, nullptr, 0);

  Serial.println("t_s,fase,PV_C,dT_C,v10_C_h,Pnet_W,pelt_pct,I1_A,I2_A,I3_A,rtd_fault");
}

void loop() {
  const uint32_t now = millis();
  btnUp.update(now); btnDown.update(now); btnCal.update(now); btnSet.update(now);
  if (btnUp.pressedEvent || btnDown.pressedEvent || btnCal.pressedEvent || btnSet.pressedEvent)
    beepUntil = now + 30;

  Shared s = snap();

  // Aviso de parada por temperatura minima
  if (s.stop == StopReason::LOW_TEMP) {
    portENTER_CRITICAL(&mux); g.stop = StopReason::NONE; portEXIT_CRITICAL(&mux);
    showNotice("Agua < 5 C: Peltier apagada");
    beepUntil = now + 800;
  }

  // Inicio y fin del registro de la curva
  static Phase lastPh = Phase::IDLE;
  if (s.phase == Phase::ENFRIANDO && lastPh != Phase::ENFRIANDO) {
    testActive = true; testDone = false;
    t0 = now; T0 = s.pv; Tmin = s.pv;
    bufCount = 0; bufHead = 0;
    Serial.printf("# INICIO enfriamiento: T0 = %.3f C\n", T0);
  }
  if (s.phase != Phase::ENFRIANDO && lastPh == Phase::ENFRIANDO) {
    testActive = false; testDone = true; tEnd = now;
    Serial.printf("# FIN enfriamiento: %lu s, T = %.3f C, Tmin = %.3f C\n",
                  (unsigned long)((tEnd - t0) / 1000), s.pv, Tmin);
  }
  lastPh = s.phase;

  // Botones
  if (s.alarm != AlarmCause::NONE) {
    if (btnCal.longEvent) {
      portENTER_CRITICAL(&mux); g.alarm = AlarmCause::NONE; g.runReq = false; portEXIT_CRITICAL(&mux);
    }
  } else {
    if (btnSet.pressedEvent) {
      switch (s.phase) {
        case Phase::IDLE:
          if (!tempOk(s, now))         showNotice("Sin lectura valida del PT100");
          else if (s.pv < T_MIN_C + 1) showNotice("Agua ya demasiado fria");
          else                         setRun(true);
          break;
        case Phase::ARRANQUE:
        case Phase::ENFRIANDO:
          setRun(false);
          break;
        case Phase::PARADA:
          showNotice("Deteniendo, espere...");
          break;
      }
    }
    if (btnUp.pressedEvent || btnDown.pressedEvent) detail = !detail;
  }

  // Muestra de la curva: 1 por segundo
  static uint32_t tSample = 0;
  if (now - tSample >= 1000) {
    tSample = now;
    if (testActive && tempOk(s, now)) {
      bufPush(s.pv);
      if (s.pv < Tmin) Tmin = s.pv;
    }
  }

  // Registro CSV: cada 5 s
  static uint32_t tLog = 0;
  if (now - tLog >= 5000) {
    tLog = now;
    const float sl = slopePerS(BUF_N);
    const float dT = (testActive || testDone) ? s.pv - T0 : NAN;
    Serial.printf("%lu,%s,%.3f,%.3f,%.3f,%.1f,%u,%.2f,%.2f,%.2f,0x%02X\n",
                  (unsigned long)(now / 1000), phaseName(s.phase), s.pv, dT,
                  sl * 3600.0f, -sl * MASA_KG * CP_J_KGK, (unsigned)s.pelt,
                  s.i60[0], s.i60[1], s.i60[2], s.rtdFault);
  }

  updateSignals(s, now);

  // Pantalla: 5 Hz, con el bus SPI tomado
  static uint32_t tDraw = 0;
  if (now - tDraw >= 200) {
    tDraw = now;
    drawUI(s, now);
    if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(150)) == pdTRUE) {
      spr.pushSprite(VX, VY);
      xSemaphoreGive(spiMutex);
    }
  }
}