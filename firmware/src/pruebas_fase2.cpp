// =====================================================================
//  pruebas_fase2.cpp  -  FIRMWARE PROVISIONAL DE PRUEBAS (FASE 2)
//  Bano termico CNM | ESP32-S3-WROOM-1U-N8 | Arduino core 2.0.x
//  (platform = espressif32@6.9.0)
//
//  NO es el firmware de produccion. Menu principal:
//    SET -> Motor agitador / Rele 40A
//    CAL -> Resistencias (SSR I, II, III) con corriente del ACS758
//    ARR -> Bomba 12 V + celda Peltier
//    ABJ -> Monitor de sensores de corriente (Vdc, Irms, ruido de cero)
//  Dentro de cada prueba: ARR/ABJ eligen fila, SET activa/desactiva,
//  CAL sale al menu. Al cambiar de pantalla TODAS las salidas se apagan.
//
//  Seguridad: una tarea en el Core 1 aplica las salidas, mide corriente
//  y apaga todo ante una falla, sin depender de la pantalla ni botones.
//  Los textos en pantalla van sin tildes (fuentes 1, 2 y 4 son ASCII).

// git commit -m "Fase 2: Prueba de perifericos y seguridad"
// =====================================================================
#include <Arduino.h>
#include <TFT_eSPI.h>
#include <Preferences.h>
#include <math.h>

// ------------------------- Pines (esquematico) -------------------------
constexpr uint8_t PIN_RELE    = 35;            // Rele 40A: motor + fase hacia los SSR
constexpr uint8_t PIN_SSR[3]  = {36, 37, 38};  // SSR R I, R II, R III
constexpr uint8_t PIN_PELT    = 39;            // Peltier (PWM)
constexpr uint8_t PIN_BOMBA   = 40;            // Bomba 12 V
constexpr uint8_t PIN_ISEN[3] = {4, 5, 6};     // ACS758 de R I, R II, R III (ADC1)
constexpr uint8_t PIN_LED_V = 48, PIN_LED_R = 47, PIN_BUZ = 42;
constexpr uint8_t PIN_UP = 15, PIN_DOWN = 16, PIN_CAL = 17, PIN_SET = 18;
constexpr uint8_t PIN_MAX_CS = 10, PIN_SD_CS = 14;

// ------------------------- Parametros a AJUSTAR ------------------------
constexpr float    VDDA_V         = 3.18f;  // Vdc de reposo medido ~1590 mV => VDDA ~3.18 V (confirma con multimetro)
constexpr float    SENS_MV_A      = 20.0f * VDDA_V / 5.0f;  // ACS758LCB-100B: 20 mV/A a 5 V
constexpr float    V_RED          = 220.0f; // tension de red para estimar potencia
constexpr float    F_RED          = 60.0f;  // frecuencia de red (Guatemala)
constexpr float    I_MAX_A        = 12.0f;  // sobrecorriente por canal (~1.25 x I nominal)
constexpr float    I_FUGA_A       = 1.0f;   // corriente "sin mando" considerada falla
constexpr float    I_MIN_ON_A     = 0.5f;   // por debajo: aviso "sin I" con SSR activo
constexpr uint32_t GRACE_MS       = 600;    // espera tras un cambio de rele/SSR
constexpr uint8_t  N_PERSIST      = 3;      // ventanas seguidas (3 x 200 ms) para confirmar una falla
constexpr uint32_t T_MAX_SSR_MS   = 20000;  // cada SSR se apaga solo tras este tiempo
constexpr uint32_t T_MAX_PELT_MS  = 60000;
constexpr uint32_t T_MAX_BOMBA_MS = 0;      // 0 = bomba enclavada hasta pulsar SET (llenado)
constexpr int      VDC_MIN_MV = 300, VDC_MAX_MV = 2900;  // reposo esperado ~ VDDA/2
constexpr int      CLIP_LO_MV = 30,  CLIP_HI_MV = 3050;  // ADC saturado
constexpr uint32_t N_WIN = 200;  // 200 muestras a 1 kHz = 200 ms = 12 ciclos exactos de 60 Hz
constexpr uint32_t N_CERO = 15;  // ventanas promediadas al capturar el cero (3 s)

// PWM (API del core 2.0.x; en el core 3.x cambian ledcSetup/ledcAttachPin)
constexpr uint8_t  PELT_CH = 0, BUZ_CH = 2;    // canales en temporizadores distintos
constexpr uint32_t PELT_HZ = 20000;            // si la Peltier va por SSR/rele: NO usar PWM
constexpr uint8_t  PELT_BITS = 10;

// ------------------------- Pantalla -------------------------
constexpr int VW = 272, VH = 100, SCREEN_W = 320, SCREEN_H = 240;
constexpr int VX = (SCREEN_W - VW) / 2;
constexpr int VY = SCREEN_H - VH - 4;
TFT_eSPI tft;
TFT_eSprite spr(&tft);
Preferences prefs;
const char* RN[3] = {"R I", "R II", "R III"};

// ------------------------- Estado compartido entre nucleos -------------------------
struct Cmd {                       // lo que pide la UI
  bool rele = false, bomba = false;
  bool ssr[3] = {false, false, false};
  uint8_t peltPct = 0;
};
struct Meas {                      // lo que mide la tarea de potencia
  float irmsRaw[3] = {0, 0, 0};    // A rms, SOLO la componente de 60 Hz, sin restar el cero
  float ibbRaw[3]  = {0, 0, 0};    // A rms de banda ancha (todo el ruido), para diagnostico
  float vdc[3] = {0, 0, 0};        // mV, nivel de reposo del ACS758
  bool  clip[3] = {false, false, false};
  bool  vOk[3] = {false, false, false};
  uint32_t seq = 0;
};
enum class AlarmCause : uint8_t { NONE, OVERCURRENT, SSR_SHORT, RELAY_STUCK, SENSOR_FAULT };
enum class Notice : uint8_t { NONE, SSR_TIMEOUT, PELT_TIMEOUT, BOMBA_TIMEOUT, PELT_NEEDS_PUMP };

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
Cmd gCmd;
Meas gMeas;
float gNoise[3] = {0, 0, 0};
AlarmCause gAlarm = AlarmCause::NONE;
uint8_t gAlarmCh = 0;
Notice gNotice = Notice::NONE;
uint8_t gNoticeCh = 0;

static Cmd  getCmd()  { portENTER_CRITICAL(&mux); Cmd c = gCmd;   portEXIT_CRITICAL(&mux); return c; }
static void putCmd(const Cmd& c) { portENTER_CRITICAL(&mux); gCmd = c; portEXIT_CRITICAL(&mux); }
static Meas getMeas() { portENTER_CRITICAL(&mux); Meas m = gMeas; portEXIT_CRITICAL(&mux); return m; }
static AlarmCause getAlarm(uint8_t& ch) {
  portENTER_CRITICAL(&mux); AlarmCause a = gAlarm; ch = gAlarmCh; portEXIT_CRITICAL(&mux); return a;
}

// Tablas de seno y coseno a 60 Hz para extraer solo esa componente (DFT de un bin).
// La corriente de una resistencia con SSR es de 60 Hz; el ruido del ADC, la PWM de la
// Peltier y los picos digitales quedan casi todos fuera de ese bin (ancho = 1000/200 = 5 Hz).
static float cosT[N_WIN], sinT[N_WIN];
static void initTables() {
  for (uint32_t n = 0; n < N_WIN; n++) {
    const double ph = 2.0 * M_PI * F_RED * n / 1000.0;
    cosT[n] = (float)cos(ph);
    sinT[n] = (float)sin(ph);
  }
}

static float corrI(float raw, float noise) {     // resta el ruido en cuadratura
  float d = raw * raw - noise * noise;
  return d > 0 ? sqrtf(d) : 0.0f;
}

static void allOutputsOffHW() {
  digitalWrite(PIN_RELE, LOW);
  for (int k = 0; k < 3; k++) digitalWrite(PIN_SSR[k], LOW);
  digitalWrite(PIN_BOMBA, LOW);
  ledcWrite(PELT_CH, 0);
}

// =====================================================================
//  CORE 1: tarea de potencia y seguridad (muestrea a 1 kHz)
// =====================================================================
static void powerTask(void*) {
  Cmd out;                                   // salidas realmente aplicadas
  uint32_t tChange = millis(), onSince[3] = {0, 0, 0}, peltSince = 0, bombaSince = 0;
  int64_t sum[3], sumSq[3];
  double sc[3], ss[3];                       // acumuladores de la componente de 60 Hz
  int vmin[3], vmax[3], clipN[3];
  uint8_t cntOver[3] = {0, 0, 0}, cntLeak[3] = {0, 0, 0}, cntSens[3] = {0, 0, 0};
  uint32_t n = 0;
  auto resetAcc = [&]() {
    for (int k = 0; k < 3; k++) {
      sum[k] = 0; sumSq[k] = 0; sc[k] = 0; ss[k] = 0;
      vmin[k] = 99999; vmax[k] = -1; clipN[k] = 0;
    }
    n = 0;
  };
  resetAcc();
  TickType_t last = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(1));
    const uint32_t now = millis();

    // 1) Muestreo de los tres ACS758
    for (int k = 0; k < 3; k++) {
      int mv = analogReadMilliVolts(PIN_ISEN[k]);
      sum[k] += mv;
      sumSq[k] += (int64_t)mv * mv;
      sc[k] += (double)mv * cosT[n];
      ss[k] += (double)mv * sinT[n];
      if (mv < vmin[k]) vmin[k] = mv;
      if (mv > vmax[k]) vmax[k] = mv;
      if (mv < CLIP_LO_MV || mv > CLIP_HI_MV) clipN[k]++;
    }
    n++;

    // 2) Copia del comando, la alarma y el ruido de cero
    Cmd want; AlarmCause alarm; float noise[3];
    portENTER_CRITICAL(&mux);
    want = gCmd; alarm = gAlarm;
    for (int k = 0; k < 3; k++) noise[k] = gNoise[k];
    portEXIT_CRITICAL(&mux);

    // 3) Enclavamientos y tiempos maximos
    if (alarm != AlarmCause::NONE) {
      want = Cmd{};                          // alarma enclavada: todo apagado
    } else {
      Notice notice = Notice::NONE; uint8_t nch = 0;
      if (want.ssr[0] + want.ssr[1] + want.ssr[2] > 1)        // solo un SSR a la vez
        for (int k = 0; k < 3; k++) want.ssr[k] = false;
      for (int k = 0; k < 3; k++)
        if (want.ssr[k] && out.ssr[k] && now - onSince[k] > T_MAX_SSR_MS) {
          want.ssr[k] = false; notice = Notice::SSR_TIMEOUT; nch = k;
        }
      if (T_MAX_BOMBA_MS && want.bomba && out.bomba && now - bombaSince > T_MAX_BOMBA_MS) {
        want.bomba = false; notice = Notice::BOMBA_TIMEOUT;
      }
      if (want.peltPct && out.peltPct && now - peltSince > T_MAX_PELT_MS) {
        want.peltPct = 0; notice = Notice::PELT_TIMEOUT;
      }
      if (want.peltPct && !want.bomba) {     // Peltier nunca sin circulacion
        want.peltPct = 0;
        if (notice == Notice::NONE) notice = Notice::PELT_NEEDS_PUMP;
      }
      if (notice != Notice::NONE) {
        portENTER_CRITICAL(&mux);
        gCmd = want; gNotice = notice; gNoticeCh = nch;
        portEXIT_CRITICAL(&mux);
      }
    }

    // 4) Aplicar salidas (solo cuando cambian)
    if (want.rele != out.rele) { digitalWrite(PIN_RELE, want.rele); tChange = now; }
    for (int k = 0; k < 3; k++)
      if (want.ssr[k] != out.ssr[k]) {
        digitalWrite(PIN_SSR[k], want.ssr[k]); tChange = now;
        if (want.ssr[k]) onSince[k] = now;
      }
    if (want.bomba != out.bomba) {
      digitalWrite(PIN_BOMBA, want.bomba);
      if (want.bomba) bombaSince = now;
    }
    if (want.peltPct != out.peltPct) {
      ledcWrite(PELT_CH, (uint32_t)want.peltPct * ((1u << PELT_BITS) - 1) / 100);
      if (want.peltPct && !out.peltPct) peltSince = now;
    }
    out = want;

    // 5) Fin de ventana: RMS por canal y verificacion de seguridad
    if (n >= N_WIN) {
      Meas m;
      AlarmCause a = AlarmCause::NONE; uint8_t ach = 0;
      const bool quiet = (now - tChange) > GRACE_MS;
      for (int k = 0; k < 3; k++) {
        double mean = (double)sum[k] / n;
        double var  = (double)sumSq[k] / n - mean * mean;      // quita el offset de reposo
        double a60  = 2.0 * sc[k] / n, b60 = 2.0 * ss[k] / n;  // fasor de 60 Hz (mV pico)
        m.vdc[k]     = (float)mean;
        m.ibbRaw[k]  = (float)(sqrt(var > 0 ? var : 0) / SENS_MV_A);
        m.irmsRaw[k] = (float)(sqrt(a60 * a60 + b60 * b60) / M_SQRT2 / SENS_MV_A);
        m.clip[k]    = clipN[k] >= 3;
        m.vOk[k]     = mean > VDC_MIN_MV && mean < VDC_MAX_MV;

        // Cada condicion debe repetirse N_PERSIST ventanas seguidas (600 ms) antes de alarmar
        const float i = corrI(m.irmsRaw[k], noise[k]);
        const bool sensBad = !m.vOk[k] && out.rele;              // sin sensor no hay potencia
        const bool over    = m.vOk[k] && (m.clip[k] || m.irmsRaw[k] > I_MAX_A);
        const bool leak    = m.vOk[k] && quiet && i > I_FUGA_A && (!out.rele || !out.ssr[k]);
        cntSens[k] = sensBad ? cntSens[k] + 1 : 0;
        cntOver[k] = over    ? cntOver[k] + 1 : 0;
        cntLeak[k] = leak    ? cntLeak[k] + 1 : 0;

        if (a != AlarmCause::NONE) continue;                    // conserva la primera causa
        if (cntSens[k] >= N_PERSIST)      { a = AlarmCause::SENSOR_FAULT; ach = k; }
        else if (cntOver[k] >= N_PERSIST) { a = AlarmCause::OVERCURRENT;  ach = k; }
        else if (cntLeak[k] >= N_PERSIST) {
          a = out.rele ? AlarmCause::SSR_SHORT : AlarmCause::RELAY_STUCK;   // I sin mando
          ach = k;
        }
      }
      if (a != AlarmCause::NONE)
        for (int k = 0; k < 3; k++) { cntSens[k] = 0; cntOver[k] = 0; cntLeak[k] = 0; }
      if (a != AlarmCause::NONE) { allOutputsOffHW(); out = Cmd{}; }
      portENTER_CRITICAL(&mux);
      m.seq = gMeas.seq + 1;
      gMeas = m;
      if (a != AlarmCause::NONE && gAlarm == AlarmCause::NONE) { gAlarm = a; gAlarmCh = ach; }
      portEXIT_CRITICAL(&mux);
      resetAcc();
    }
  }
}

// =====================================================================
//  UI: botones, menu, pantalla, LEDs y buzzer
// =====================================================================
constexpr uint32_t DEBOUNCE_MS = 30, LONG_MS = 3000;

struct Button {
  uint8_t pin;
  bool stable = false, lastRaw = false, longFired = false;
  uint32_t tChange = 0, tPress = 0;
  bool pressedEvent = false, releasedEvent = false, longEvent = false;
  explicit Button(uint8_t p) : pin(p) {}
  void begin() { pinMode(pin, INPUT_PULLUP); }
  void update(uint32_t now) {
    pressedEvent = releasedEvent = longEvent = false;
    bool raw = (digitalRead(pin) == LOW);
    if (raw != lastRaw) { lastRaw = raw; tChange = now; }
    if ((now - tChange) >= DEBOUNCE_MS && raw != stable) {
      stable = raw;
      if (stable) { pressedEvent = true; tPress = now; longFired = false; }
      else        { releasedEvent = true; }
    }
    if (stable && !longFired && (now - tPress) >= LONG_MS) { longFired = true; longEvent = true; }
  }
};
Button btnUp(PIN_UP), btnDown(PIN_DOWN), btnCal(PIN_CAL), btnSet(PIN_SET);

enum class Screen : uint8_t { MAIN, MOTOR, RES, COOL, SENS, ALARM };
Screen screen = Screen::MAIN;
int cursor = 0;
uint32_t screenAt = 0, releOnAt = 0, ssrOnAt[3] = {0, 0, 0}, peltOnAt = 0, bombaOnAt = 0;
char noticeTxt[40] = "";
uint32_t noticeUntil = 0, beepUntil = 0;

static void showNotice(const char* t) {
  strncpy(noticeTxt, t, sizeof(noticeTxt) - 1);
  noticeTxt[sizeof(noticeTxt) - 1] = 0;
  noticeUntil = millis() + 3000;
}

static void goTo(Screen s) {        // toda transicion apaga las salidas
  putCmd(Cmd{});
  screen = s; cursor = 0; screenAt = millis();
}

static void updateUI(uint32_t now) {
  uint8_t ach;
  if (getAlarm(ach) != AlarmCause::NONE && screen != Screen::ALARM) {
    putCmd(Cmd{});
    screen = Screen::ALARM;
  }
  Cmd c = getCmd();

  switch (screen) {
    case Screen::MAIN:
      if      (btnSet.pressedEvent)  goTo(Screen::MOTOR);
      else if (btnCal.pressedEvent)  goTo(Screen::RES);
      else if (btnUp.pressedEvent)   goTo(Screen::COOL);
      else if (btnDown.pressedEvent) goTo(Screen::SENS);
      break;

    case Screen::MOTOR:
      if (btnSet.pressedEvent) { c.rele = !c.rele; if (c.rele) releOnAt = now; putCmd(c); }
      if (btnCal.pressedEvent) goTo(Screen::MAIN);
      break;

    case Screen::RES:              // filas: 0 = RELE, 1..3 = SSR
      if (btnUp.pressedEvent)   cursor = (cursor + 3) % 4;
      if (btnDown.pressedEvent) cursor = (cursor + 1) % 4;
      if (btnSet.pressedEvent) {
        if (cursor == 0) {
          c.rele = !c.rele; if (c.rele) releOnAt = now;
        } else {
          int k = cursor - 1; bool nv = !c.ssr[k];
          for (int j = 0; j < 3; j++) c.ssr[j] = false;   // un SSR a la vez
          c.ssr[k] = nv;
          if (nv) { ssrOnAt[k] = now; if (!c.rele) showNotice("Rele OFF: solo prueba de mando"); }
        }
        putCmd(c);
      }
      if (btnCal.pressedEvent) goTo(Screen::MAIN);
      break;

    case Screen::COOL:             // filas: 0 = BOMBA, 1 = PELTIER
      if (btnUp.pressedEvent || btnDown.pressedEvent) cursor ^= 1;
      if (btnSet.pressedEvent) {
        if (cursor == 0) {
          c.bomba = !c.bomba;
          if (c.bomba) bombaOnAt = now; else c.peltPct = 0;
        } else if (!c.bomba) {
          showNotice("Encienda la bomba primero");
        } else {
          uint8_t old = c.peltPct;
          c.peltPct = (c.peltPct >= 100) ? 0 : c.peltPct + 25;
          if (!old && c.peltPct) peltOnAt = now;
        }
        putCmd(c);
      }
      if (btnCal.pressedEvent) goTo(Screen::MAIN);
      break;

    case Screen::SENS: {
      // Captura del cero: promedia I^2 de N_CERO ventanas (3 s) con todo apagado
      static bool capturing = false;
      static uint32_t capN = 0, capSeq = 0;
      static double cap2[3];
      if (btnSet.pressedEvent && !capturing) {
        if (now - screenAt < 1500) { showNotice("Espere 2 s y repita"); break; }
        capturing = true; capN = 0; capSeq = getMeas().seq;
        for (int k = 0; k < 3; k++) cap2[k] = 0;
        showNotice("Capturando cero (3 s)...");
      }
      if (capturing) {
        Meas m = getMeas();
        if (m.seq != capSeq) {
          capSeq = m.seq;
          bool ok = true;
          for (int k = 0; k < 3; k++) {
            if (!m.vOk[k]) ok = false;
            cap2[k] += (double)m.irmsRaw[k] * m.irmsRaw[k];
          }
          if (!ok) { capturing = false; showNotice("Sensor fuera de rango"); break; }
          if (++capN >= N_CERO) {
            capturing = false;
            float nz[3];
            bool high = false;
            for (int k = 0; k < 3; k++) { nz[k] = (float)sqrt(cap2[k] / capN); if (nz[k] > 0.5f) high = true; }
            if (high) { showNotice("Cero > 0.5 A: revise ruido"); break; }
            portENTER_CRITICAL(&mux);
            for (int k = 0; k < 3; k++) gNoise[k] = nz[k];
            portEXIT_CRITICAL(&mux);
            for (int k = 0; k < 3; k++) { char key[3] = {'n', (char)('0' + k), 0}; prefs.putFloat(key, nz[k]); }
            showNotice("Cero capturado y guardado");
          }
        }
      }
      if (btnCal.pressedEvent) { capturing = false; goTo(Screen::MAIN); }
      break;
    }

    case Screen::ALARM:
      if (btnCal.longEvent) {      // reconocer (solo en firmware de pruebas)
        portENTER_CRITICAL(&mux);
        gAlarm = AlarmCause::NONE; gCmd = Cmd{};
        portEXIT_CRITICAL(&mux);
        screen = Screen::MAIN; cursor = 0; screenAt = now;
      }
      break;
  }
}

static void handleTaskNotice() {
  portENTER_CRITICAL(&mux);
  Notice nt = gNotice; uint8_t ch = gNoticeCh; gNotice = Notice::NONE;
  portEXIT_CRITICAL(&mux);
  char b[40];
  switch (nt) {
    case Notice::SSR_TIMEOUT:     snprintf(b, sizeof(b), "%s apagada por tiempo", RN[ch]); showNotice(b); break;
    case Notice::PELT_TIMEOUT:    showNotice("Peltier apagada por tiempo"); break;
    case Notice::BOMBA_TIMEOUT:   showNotice("Bomba apagada por tiempo"); break;
    case Notice::PELT_NEEDS_PUMP: showNotice("Peltier requiere bomba"); break;
    default: break;
  }
}

static void updateSignals(uint32_t now) {
  uint8_t ch;
  const bool alarm = getAlarm(ch) != AlarmCause::NONE;
  const Cmd c = getCmd();
  const bool active = c.rele || c.bomba || c.peltPct || c.ssr[0] || c.ssr[1] || c.ssr[2];
  digitalWrite(PIN_LED_V, (!alarm && !active) ? HIGH : LOW);
  digitalWrite(PIN_LED_R, alarm ? HIGH : ((active && (now / 250) % 2) ? HIGH : LOW));
  uint32_t f = 0;
  if (alarm) f = ((now / 500) % 2) ? 0 : 2500;
  else if (now < beepUntil) f = 3000;
  static uint32_t lastF = 1;
  if (f != lastF) { ledcWriteTone(BUZ_CH, f); lastF = f; }
}

// ------------------------- Dibujo -------------------------
static void footer(const char* left, uint16_t leftColor, const char* hint, uint16_t bg, uint16_t line) {
  spr.drawFastHLine(0, 82, VW, line);
  if (millis() < noticeUntil) {
    spr.setTextColor(TFT_YELLOW, bg);
    spr.drawString(noticeTxt, 6, 86, 2);
    return;
  }
  spr.setTextColor(leftColor, bg);
  spr.drawString(left, 6, 86, 2);
  spr.setTextDatum(TR_DATUM);
  spr.setTextColor(TFT_LIGHTGREY, bg);
  spr.drawString(hint, VW - 4, 89, 1);
  spr.setTextDatum(TL_DATUM);
}

static void rowBg(int r, int y, uint16_t& bg) {
  bg = (r == cursor) ? TFT_NAVY : TFT_BLACK;
  if (r == cursor) spr.fillRect(1, y - 2, VW - 2, 20, TFT_NAVY);
}

static void drawMain() {
  spr.setTextColor(TFT_CYAN, TFT_BLACK);
  spr.drawString("PRUEBAS FASE 2 - BANO TERMICO", 6, 2, 2);
  const char* l[4] = {"SET  > Motor / Rele 40A", "CAL  > Resistencias (SSR)",
                      "ARR  > Bomba + Peltier",  "ABJ  > Sensores de corriente"};
  spr.setTextColor(TFT_WHITE, TFT_BLACK);
  for (int i = 0; i < 4; i++) spr.drawString(l[i], 6, 19 + i * 15, 2);
  footer("Todo OFF", TFT_GREEN, "Elija una prueba", TFT_BLACK, TFT_DARKGREY);
}

static void drawMotor(uint32_t now, const Cmd& c, const Meas& m, const float* nz) {
  char b[48];
  spr.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  spr.drawString("MOTOR AGITADOR / RELE 40A", 6, 2, 2);
  spr.setTextColor(c.rele ? TFT_GREEN : TFT_DARKGREY, TFT_BLACK);
  spr.drawString(c.rele ? "ON" : "OFF", 6, 24, 4);
  if (c.rele) {
    snprintf(b, sizeof(b), "t = %u s", (unsigned)((now - releOnAt) / 1000));
    spr.setTextColor(TFT_WHITE, TFT_BLACK);
    spr.drawString(b, 90, 30, 2);
  }
  spr.setTextColor(TFT_ORANGE, TFT_BLACK);
  spr.drawString("El rele tambien energiza la fase de los SSR", 6, 54, 1);
  snprintf(b, sizeof(b), "I: %.1f / %.1f / %.1f A",
           corrI(m.irmsRaw[0], nz[0]), corrI(m.irmsRaw[1], nz[1]), corrI(m.irmsRaw[2], nz[2]));
  spr.setTextColor(TFT_WHITE, TFT_BLACK);
  spr.drawString(b, 6, 64, 2);
  footer("MOTOR", TFT_WHITE, "SET on/off  CAL salir", TFT_BLACK, TFT_DARKGREY);
}

static void drawRes(uint32_t now, const Cmd& c, const Meas& m, const float* nz) {
  const char* names[4] = {"RELE 40A", "R I", "R II", "R III"};
  char b[24];
  for (int r = 0; r < 4; r++) {
    const int y = 3 + r * 20;
    uint16_t bg; rowBg(r, y, bg);
    spr.setTextColor(TFT_WHITE, bg);
    spr.drawString(names[r], 6, y, 2);
    const bool on = (r == 0) ? c.rele : c.ssr[r - 1];
    spr.setTextColor(on ? TFT_GREEN : TFT_DARKGREY, bg);
    spr.drawString(on ? "ON" : "OFF", 76, y, 2);
    if (r == 0) {
      spr.setTextColor(TFT_LIGHTGREY, bg);
      spr.drawString(c.rele ? "motor + fase SSR" : "sin fase en SSR", 120, y + 4, 1);
      continue;
    }
    const int k = r - 1;
    const float i = corrI(m.irmsRaw[k], nz[k]);
    const bool sinI = on && c.rele && (now - ssrOnAt[k] > 1000) && i < I_MIN_ON_A;
    snprintf(b, sizeof(b), "%5.2f A", i);
    spr.setTextColor(sinI ? TFT_ORANGE : TFT_WHITE, bg);
    spr.drawString(sinI ? "sin I" : b, 112, y, 2);
    snprintf(b, sizeof(b), "%4.0f W", i * V_RED);
    spr.setTextColor(TFT_WHITE, bg);
    spr.drawString(b, 172, y, 2);
    if (on) {
      uint32_t el = now - ssrOnAt[k];
      unsigned rest = el < T_MAX_SSR_MS ? (unsigned)((T_MAX_SSR_MS - el) / 1000) : 0;
      snprintf(b, sizeof(b), "%us", rest);
      spr.setTextColor(TFT_YELLOW, bg);
      spr.drawString(b, 238, y, 2);
    }
  }
  footer("RESIST.", TFT_WHITE, "ARR/ABJ sel SET on/off CAL salir", TFT_BLACK, TFT_DARKGREY);
}

static void drawCool(uint32_t now, const Cmd& c, const Meas& m, const float* nz) {
  char b[40];
  for (int r = 0; r < 2; r++) {
    const int y = 4 + r * 22;
    uint16_t bg; rowBg(r, y, bg);
    spr.setTextColor(TFT_WHITE, bg);
    spr.drawString(r == 0 ? "BOMBA 12V" : "PELTIER", 6, y, 2);
    if (r == 0) {
      spr.setTextColor(c.bomba ? TFT_GREEN : TFT_DARKGREY, bg);
      spr.drawString(c.bomba ? "ON" : "OFF", 110, y, 2);
      if (c.bomba) { snprintf(b, sizeof(b), "t=%us", (unsigned)((now - bombaOnAt) / 1000)); spr.setTextColor(TFT_WHITE, bg); spr.drawString(b, 190, y, 2); }
    } else {
      snprintf(b, sizeof(b), "%u %%", (unsigned)c.peltPct);
      spr.setTextColor(c.peltPct ? TFT_CYAN : TFT_DARKGREY, bg);
      spr.drawString(b, 110, y, 2);
      if (c.peltPct) { snprintf(b, sizeof(b), "t=%us", (unsigned)((now - peltOnAt) / 1000)); spr.setTextColor(TFT_WHITE, bg); spr.drawString(b, 190, y, 2); }
    }
  }
  spr.setTextColor(TFT_ORANGE, TFT_BLACK);
  spr.drawString("Peltier: SET sube 25 %, requiere bomba ON", 6, 52, 1);
  // Corrientes visibles aqui para ver si la bomba o la PWM meten ruido a los ACS758
  snprintf(b, sizeof(b), "I60: %.2f / %.2f / %.2f A",
           corrI(m.irmsRaw[0], nz[0]), corrI(m.irmsRaw[1], nz[1]), corrI(m.irmsRaw[2], nz[2]));
  spr.setTextColor(TFT_WHITE, TFT_BLACK);
  spr.drawString(b, 6, 64, 2);
  footer("ENFRIAM.", TFT_WHITE, "ARR/ABJ sel SET accion CAL salir", TFT_BLACK, TFT_DARKGREY);
}

static void drawSens(const Meas& m, const float* nz) {
  char b[16];
  // I60 = corriente de 60 Hz (la que se usa para seguridad), Cero = residuo capturado,
  // Banda = rms de banda ancha sin filtrar (solo diagnostico del ruido)
  spr.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  spr.drawString("Canal", 6, 2, 2);   spr.drawString("Vdc mV", 52, 2, 2);
  spr.drawString("I60 A", 114, 2, 2); spr.drawString("Cero", 170, 2, 2);
  spr.drawString("Banda", 220, 2, 2);
  for (int k = 0; k < 3; k++) {
    const int y = 22 + k * 20;
    spr.setTextColor(TFT_WHITE, TFT_BLACK);
    spr.drawString(RN[k], 6, y, 2);
    snprintf(b, sizeof(b), "%4.0f", m.vdc[k]);
    spr.setTextColor(m.vOk[k] ? TFT_GREEN : TFT_RED, TFT_BLACK);
    spr.drawString(m.vOk[k] ? b : "FALLA", 52, y, 2);
    snprintf(b, sizeof(b), "%5.2f", corrI(m.irmsRaw[k], nz[k]));
    spr.setTextColor(m.clip[k] ? TFT_RED : TFT_WHITE, TFT_BLACK);
    spr.drawString(b, 114, y, 2);
    snprintf(b, sizeof(b), "%4.2f", nz[k]);
    spr.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    spr.drawString(b, 170, y, 2);
    snprintf(b, sizeof(b), "%4.2f", m.ibbRaw[k]);
    spr.setTextColor(TFT_DARKGREY, TFT_BLACK);
    spr.drawString(b, 220, y, 2);
  }
  footer("SENSORES", TFT_WHITE, "SET capturar cero  CAL salir", TFT_BLACK, TFT_DARKGREY);
}

static void drawAlarm() {
  uint8_t ch; AlarmCause a = getAlarm(ch);
  const uint16_t bg = TFT_MAROON;
  char l1[40]; const char* l2 = "";
  switch (a) {
    case AlarmCause::OVERCURRENT:  snprintf(l1, sizeof(l1), "SOBRECORRIENTE %s", RN[ch]); l2 = "Revise carga, cableado y SSR"; break;
    case AlarmCause::SSR_SHORT:    snprintf(l1, sizeof(l1), "%s: I con SSR OFF", RN[ch]); l2 = "Posible SSR en corto. Rele abierto."; break;
    case AlarmCause::RELAY_STUCK:  snprintf(l1, sizeof(l1), "%s: I con RELE OFF", RN[ch]); l2 = "Rele pegado? DESCONECTE LA RED"; break;
    case AlarmCause::SENSOR_FAULT: snprintf(l1, sizeof(l1), "Sensor %s fuera rango", RN[ch]); l2 = "Revise VDDA, DB15 y ACS758"; break;
    default:                       snprintf(l1, sizeof(l1), "ALARMA"); break;
  }
  spr.fillSprite(bg);
  spr.drawRect(0, 0, VW, VH, TFT_RED);
  spr.setTextColor(TFT_YELLOW, bg);
  spr.drawString("ALARMA - SALIDAS OFF", 6, 4, 4);
  spr.setTextColor(TFT_WHITE, bg);
  spr.drawString(l1, 6, 38, 2);
  spr.drawString(l2, 6, 60, 1);
  footer("ALARMA", TFT_YELLOW, "Mantener CAL 3 s: reconocer", bg, TFT_RED);
}

static void drawUI(uint32_t now) {
  const Cmd c = getCmd();
  const Meas m = getMeas();
  float nz[3];
  portENTER_CRITICAL(&mux);
  for (int k = 0; k < 3; k++) nz[k] = gNoise[k];
  portEXIT_CRITICAL(&mux);

  if (screen == Screen::ALARM) { drawAlarm(); return; }
  spr.fillSprite(TFT_BLACK);
  spr.drawRect(0, 0, VW, VH, TFT_DARKGREY);
  switch (screen) {
    case Screen::MAIN:  drawMain(); break;
    case Screen::MOTOR: drawMotor(now, c, m, nz); break;
    case Screen::RES:   drawRes(now, c, m, nz); break;
    case Screen::COOL:  drawCool(now, c, m, nz); break;
    case Screen::SENS:  drawSens(m, nz); break;
    default: break;
  }
}

static void logSerial() {         // CSV para documentar las pruebas
  static uint32_t lastSeq = 0, div = 0;
  const Meas m = getMeas();
  if (m.seq == lastSeq) return;
  lastSeq = m.seq;
  if (++div < 5) return;          // 5 ventanas = 1 s
  div = 0;
  const Cmd c = getCmd();
  float nz[3];
  portENTER_CRITICAL(&mux);
  for (int k = 0; k < 3; k++) nz[k] = gNoise[k];
  portEXIT_CRITICAL(&mux);
  Serial.printf("%u,%d,%d,%d,%d,%d,%u,%.2f,%.2f,%.2f,%.0f,%.0f,%.0f,%.2f,%.2f,%.2f\n",
                (unsigned)millis(), c.rele, c.ssr[0], c.ssr[1], c.ssr[2], c.bomba, (unsigned)c.peltPct,
                corrI(m.irmsRaw[0], nz[0]), corrI(m.irmsRaw[1], nz[1]), corrI(m.irmsRaw[2], nz[2]),
                m.vdc[0], m.vdc[1], m.vdc[2], m.ibbRaw[0], m.ibbRaw[1], m.ibbRaw[2]);
}

// =====================================================================
void setup() {
  // 1) Salidas de potencia en estado seguro, antes que cualquier otra cosa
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

  // 3) ADC para los ACS758
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);   // rango ~0-3.1 V en el S3

  Serial.begin(115200);
  delay(1000);
  Serial.println("Pruebas Fase 2 - arrancando");

  tft.init();
  tft.setRotation(3);
  tft.fillScreen(TFT_BLACK);
  if (!spr.createSprite(VW, VH)) Serial.println("ERROR: sin RAM para sprite");

  prefs.begin("pruebas3", false);   // espacio nuevo: descarta los ceros viejos de banda ancha
  for (int k = 0; k < 3; k++) { char key[3] = {'n', (char)('0' + k), 0}; gNoise[k] = prefs.getFloat(key, 0.0f); }

  initTables();
  xTaskCreatePinnedToCore(powerTask, "power", 4096, nullptr, 3, nullptr, 1);
  Serial.println("t_ms,rele,ssr1,ssr2,ssr3,bomba,pelt_pct,I1_A,I2_A,I3_A,V1_mV,V2_mV,V3_mV,Ibb1_A,Ibb2_A,Ibb3_A");
}

void loop() {
  const uint32_t now = millis();
  btnUp.update(now); btnDown.update(now); btnCal.update(now); btnSet.update(now);
  if (btnUp.pressedEvent || btnDown.pressedEvent || btnCal.pressedEvent || btnSet.pressedEvent)
    beepUntil = now + 30;

  handleTaskNotice();
  updateUI(now);
  updateSignals(now);
  logSerial();

  static uint32_t tDraw = 0;
  if (now - tDraw >= 100) {
    tDraw = now;
    drawUI(now);
    spr.pushSprite(VX, VY);
  }
}