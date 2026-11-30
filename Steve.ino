/*
  HX711 Hook Tensile Tester v3.0 - with LCD keypad shield (Jaycar XC4454)
 
  Measures the breaking force of 3D printed hooks. The LCD shield sits on top of the
  Arduino and the five buttons drive everything, so no PC is needed once calibrated.
  The Serial Plotter still works at 115200 baud (Force_N, Peak_N, Limit_N).
 
  BUTTONS
    LEFT / RIGHT   change page:  LIVE -> RESULT -> STATS -> SETTINGS
    UP / DOWN      LIVE: switch N / kgf    RESULT, STATS: next/prev view    SETTINGS: pick item
    SELECT         LIVE/RESULT: tare + arm next test (during a test: abort)
                   STATS: clear batch stats     SETTINGS: edit the item / run it
    In an edit:    UP/DOWN change (hold to speed up), SELECT save, LEFT cancel
    Buttons are locked while a test is running, except SELECT (abort).
    The RESET button on the shield resets the Arduino.
 
  WIRING
    LCD shield stacks on the Arduino: LCD on D4-D9, buttons on A0, backlight on D10.
    HX711 DT -> SDA (A4), SCK -> SCL (A5), VCC -> 5V, GND -> GND.
    If your shield differs, change the pins below.
 
  Libraries: HX711 by Bogdan Necula (Library Manager). LiquidCrystal and EEPROM are built in.
*/
 
#include <LiquidCrystal.h>
#include <HX711.h>
#include <EEPROM.h>
 
// ===================== Pins =====================
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);     // RS, EN, D4, D5, D6, D7
const uint8_t BTN_PIN = A0;              // all five buttons share this analog input
const uint8_t BL_PIN  = 10;              // backlight control
const uint8_t HX_DOUT = A4;              // HX711 DT  -> SDA pin (same as A4)
const uint8_t HX_SCK  = A5;              // HX711 SCK -> SCL pin (same as A5)
 
// ===================== Constants =====================
const float         G              = 9.80665f;
const float         EMA_ALPHA      = 0.35f;   // 0..1, higher = less smoothing
const uint8_t       BREAK_CONFIRM  = 3;       // samples below threshold to call a break
const float         OVERLOAD_FRAC  = 0.95f;   // warn at this fraction of the cell rating
const unsigned long LCD_REFRESH_MS = 150;
const bool          SERIAL_PLOT    = true;    // false = silence the Serial Plotter stream
 
// ===================== Settings (EEPROM) =====================
struct Config {
  uint16_t magic;
  float calFactor;    // counts per Newton
  float areaMm2;      // cross-section at the failure point
  float ratedN;       // load cell rating in Newtons
  float startN;       // force that starts a test
  float dropRatio;    // break when force < peak * dropRatio
  uint8_t useKgf;     // 0 = N, 1 = kgf on the display
  uint8_t backlight;  // 1 = on
};
const uint16_t CFG_MAGIC = 0xB10E;
const Config CFG_DEFAULTS = { CFG_MAGIC, -7050.0f, 20.0f, 196.0f, 2.0f, 0.50f, 0, 1 };
Config cfg;
 
void cfgSave() { EEPROM.put(0, cfg); }
void cfgLoad() {
  EEPROM.get(0, cfg);
  if (cfg.magic != CFG_MAGIC) { cfg = CFG_DEFAULTS; cfgSave(); }
}
 
// ===================== Types =====================
enum State   : uint8_t { IDLE, LOADING, BROKEN };
enum Page    : uint8_t { PG_LIVE, PG_RESULT, PG_STATS, PG_SETTINGS, PG_COUNT };
enum Mode    : uint8_t { M_BROWSE, M_EDIT, M_CAL_UNLOAD, M_CAL_MASS, M_CONFIRM };
enum Btn     : uint8_t { B_NONE, B_RIGHT, B_UP, B_DOWN, B_LEFT, B_SELECT };
enum Setting : uint8_t { S_AREA, S_RATED, S_START, S_DROP, S_UNITS, S_LIGHT, S_CAL, S_CLRSTATS, S_DEFAULTS, S_COUNT };
enum Confirm : uint8_t { CONF_STATS, CONF_DEFAULTS };
 
// ===================== State =====================
HX711 scale;
 
State   state = IDLE;
Page    page  = PG_LIVE;
Mode    mode  = M_BROWSE;
Confirm confirmWhat = CONF_STATS;
uint8_t subIdx = 0;              // sub-view (RESULT/STATS) or selected item (SETTINGS)
float   editVal = 0;
uint16_t calMassG = 1000;
uint8_t holdMult = 1;            // 1 / 5 / 20 while a button is held
 
float filtered = 0, peakN = 0;
unsigned long tStart = 0, tPeak = 0;
uint8_t belowCount = 0;
 
// last test result
bool  hasResult = false;
float lastPeak = 0, lastTime = 0, lastRate = 0, lastStress = 0;
uint16_t testNo = 0;
 
// ===================== Filter (median-of-3 -> EMA) =====================
float win[3]; uint8_t winN = 0; bool emaInit = false; float ema = 0;
 
float median3(float a, float b, float c) {
  if ((a >= b && a <= c) || (a <= b && a >= c)) return a;
  if ((b >= a && b <= c) || (b <= a && b >= c)) return b;
  return c;
}
void filterReset() { winN = 0; emaInit = false; }
float filterUpdate(float x) {
  win[2] = win[1]; win[1] = win[0]; win[0] = x;
  if (winN < 3) winN++;
  float m = (winN < 3) ? x : median3(win[0], win[1], win[2]);   // kills single-sample spikes
  if (!emaInit) { ema = m; emaInit = true; }
  else ema += EMA_ALPHA * (m - ema);
  return ema;
}
 
// ===================== Batch statistics (Welford) =====================
struct Stats {
  uint16_t n; float mean, m2, mn, mx;
  void reset() { n = 0; mean = 0; m2 = 0; mn = 0; mx = 0; }
  void add(float x) {
    if (n == 0) { mn = mx = x; } else { if (x < mn) mn = x; if (x > mx) mx = x; }
    n++;
    float d = x - mean; mean += d / n; m2 += d * (x - mean);
  }
  float sd()  const { return n > 1 ? sqrt(m2 / (n - 1)) : 0; }
  float cov() const { return mean > 0 ? 100.0f * sd() / mean : 0; }
} stats;
 
// ===================== LCD helpers =====================
void lcdField(uint8_t col, uint8_t row, const char* s, uint8_t width) {
  lcd.setCursor(col, row);
  uint8_t i = 0;
  while (i < width && s[i]) lcd.write((uint8_t)s[i++]);
  while (i < width) { lcd.write((uint8_t)' '); i++; }
}
void lcdRow(uint8_t row, const char* s) { lcdField(0, row, s, 16); }
 
// 5 custom characters: 1..5 filled columns, used for the force bar
void loadBarChars() {
  for (uint8_t i = 0; i < 5; i++) {
    uint8_t pat = (0x1F << (4 - i)) & 0x1F;
    uint8_t c[8];
    for (uint8_t j = 0; j < 8; j++) c[j] = pat;
    lcd.createChar(i, c);
  }
}
void drawBar(uint8_t col, uint8_t row, uint8_t cells, float frac) {
  if (frac < 0) frac = 0;
  if (frac > 1) frac = 1;
  int total = (int)(frac * cells * 5 + 0.5f);
  lcd.setCursor(col, row);
  for (uint8_t c = 0; c < cells; c++) {
    int n = total - c * 5;
    if (n > 5) n = 5;
    if (n <= 0) lcd.write((uint8_t)' ');
    else        lcd.write((uint8_t)(n - 1));
  }
}
 
void flash(const char* a, const char* b, uint16_t ms) {
  lcdRow(0, a); lcdRow(1, b); delay(ms);
}
 
void applyBacklight() {
  // D10 drives the backlight transistor: floating = on, pulled low = off.
  if (cfg.backlight) pinMode(BL_PIN, INPUT);
  else { pinMode(BL_PIN, OUTPUT); digitalWrite(BL_PIN, LOW); }
}
 
// "12.3N" or "1.25kgf" depending on the units setting
void fmtForce(char* out, float newtons) {
  char t[16];
  if (cfg.useKgf) { dtostrf(newtons / G, 1, 2, t); snprintf_P(out, 16, PSTR("%skgf"), t); }
  else            { dtostrf(newtons, 1, 1, t);     snprintf_P(out, 16, PSTR("%sN"), t); }
}
 
// ===================== Buttons =====================
uint8_t readRaw() {
  int a = analogRead(BTN_PIN);          // Jaycar XC4454 approx: R 0, U 100, D 255, L 410, SEL 640, none 1023
  if (a > 831) return B_NONE;           // cutoffs taken from Jaycar's own STROBE_AND_TACHO example
  if (a > 523) return B_SELECT;
  if (a > 331) return B_LEFT;
  if (a > 177) return B_DOWN;
  if (a > 50)  return B_UP;
  return B_RIGHT;
}
 
// Returns one event per press. UP/DOWN auto-repeat (and speed up) when allowRepeat is set.
uint8_t pollButton(bool allowRepeat) {
  static uint8_t last = B_NONE, stable = B_NONE;
  static unsigned long tChange = 0, tPress = 0, tRepeat = 0;
  unsigned long now = millis();
  uint8_t r = readRaw();
  if (r != last) { last = r; tChange = now; }
  if (now - tChange < 30) return B_NONE;               // debounce
  if (r != stable) {
    stable = r;
    holdMult = 1;
    if (r != B_NONE) { tPress = tRepeat = now; return r; }
    return B_NONE;
  }
  if (allowRepeat && (stable == B_UP || stable == B_DOWN)) {
    unsigned long held = now - tPress;
    if (held > 400) {
      holdMult = (held > 2500) ? 20 : (held > 1200) ? 5 : 1;
      unsigned long interval = (held > 1200) ? 60 : 150;
      if (now - tRepeat >= interval) { tRepeat = now; return stable; }
    }
  }
  return B_NONE;
}
 
// ===================== Test control =====================
void armTest() {
  state = IDLE;
  peakN = 0; tStart = tPeak = 0; belowCount = 0;
  filterReset();
}
 
void doTare() {
  lcdRow(0, "Taring...");
  lcdRow(1, "Keep cell clear");
  scale.tare(20);
  armTest();
}
 
void reportBreak() {
  lastPeak   = peakN;
  lastTime   = (tPeak - tStart) / 1000.0f;
  lastRate   = (lastTime > 0) ? lastPeak / lastTime : 0;
  lastStress = (cfg.areaMm2 > 0) ? lastPeak / cfg.areaMm2 : 0;
  stats.add(lastPeak);
  testNo = stats.n;
  hasResult = true;
 
  Serial.println();
  Serial.print(F("BREAK #")); Serial.print(testNo);
  Serial.print(F("  peak ")); Serial.print(lastPeak, 2);
  Serial.print(F(" N (")); Serial.print(lastPeak / G, 3);
  Serial.print(F(" kgf)  t ")); Serial.print(lastTime, 2);
  Serial.print(F(" s  rate ")); Serial.print(lastRate, 2);
  Serial.print(F(" N/s  stress ")); Serial.print(lastStress, 2);
  Serial.println(F(" MPa"));
 
  page = PG_RESULT; subIdx = 0;
}
 
void runTest(float f, unsigned long now) {
  switch (state) {
    case IDLE:
      if (f > cfg.startN) {
        state = LOADING;
        tStart = tPeak = now; peakN = f; belowCount = 0;
        page = PG_LIVE; subIdx = 0;
      }
      break;
 
    case LOADING:
      if (f > peakN) { peakN = f; tPeak = now; belowCount = 0; }
      // debounced break detection: must stay below the threshold for N samples
      if (f < peakN * cfg.dropRatio) {
        if (++belowCount >= BREAK_CONFIRM) { state = BROKEN; reportBreak(); }
      } else belowCount = 0;
      break;
 
    case BROKEN:
      break;   // hold the peak until re-armed
  }
}
 
// ===================== Settings menu =====================
void settingName(uint8_t i, char* out) {
  switch (i) {
    case S_AREA:     strcpy_P(out, PSTR("Area"));     break;
    case S_RATED:    strcpy_P(out, PSTR("Rated"));    break;
    case S_START:    strcpy_P(out, PSTR("Start"));    break;
    case S_DROP:     strcpy_P(out, PSTR("Drop"));     break;
    case S_UNITS:    strcpy_P(out, PSTR("Units"));    break;
    case S_LIGHT:    strcpy_P(out, PSTR("Light"));    break;
    case S_CAL:      strcpy_P(out, PSTR("Calibrate")); break;
    case S_CLRSTATS: strcpy_P(out, PSTR("Clr stats")); break;
    default:         strcpy_P(out, PSTR("Defaults")); break;
  }
}
 
float settingValue(uint8_t i) {
  switch (i) {
    case S_AREA:  return cfg.areaMm2;
    case S_RATED: return cfg.ratedN;
    case S_START: return cfg.startN;
    case S_DROP:  return cfg.dropRatio;
    case S_UNITS: return cfg.useKgf;
    case S_LIGHT: return cfg.backlight;
    default:      return 0;
  }
}
 
void fmtSetting(uint8_t i, float v, char* out) {
  char t[16];
  switch (i) {
    case S_AREA:  dtostrf(v, 1, 1, t); snprintf_P(out, 16, PSTR("%smm2"), t); break;
    case S_RATED: dtostrf(v, 1, 0, t); snprintf_P(out, 16, PSTR("%sN"), t);   break;
    case S_START: dtostrf(v, 1, 1, t); snprintf_P(out, 16, PSTR("%sN"), t);   break;
    case S_DROP:  dtostrf(v, 1, 2, out); break;
    case S_UNITS: if (v > 0.5f) strcpy_P(out, PSTR("kgf")); else strcpy_P(out, PSTR("N")); break;
    case S_LIGHT: if (v > 0.5f) strcpy_P(out, PSTR("ON"));  else strcpy_P(out, PSTR("OFF")); break;
    default:      strcpy_P(out, PSTR("SEL")); break;
  }
}
 
void beginSetting(uint8_t s) {
  if (s == S_CAL)           { mode = M_CAL_UNLOAD; }
  else if (s == S_CLRSTATS) { confirmWhat = CONF_STATS;    mode = M_CONFIRM; }
  else if (s == S_DEFAULTS) { confirmWhat = CONF_DEFAULTS; mode = M_CONFIRM; }
  else                      { editVal = settingValue(s);   mode = M_EDIT; }
}
 
void editAdjust(int dir) {
  float m = (float)holdMult;
  switch (subIdx) {
    case S_AREA:  editVal += dir * 0.1f * m;  if (editVal < 0.1f) editVal = 0.1f;  if (editVal > 2000) editVal = 2000; break;
    case S_RATED: editVal += dir * 1.0f * m;  if (editVal < 1)    editVal = 1;     if (editVal > 50000) editVal = 50000; break;
    case S_START: editVal += dir * 0.1f * m;  if (editVal < 0.1f) editVal = 0.1f;  if (editVal > 500) editVal = 500; break;
    case S_DROP:  editVal += dir * 0.01f * m; if (editVal < 0.10f) editVal = 0.10f; if (editVal > 0.95f) editVal = 0.95f; break;
    default:      editVal = (editVal > 0.5f) ? 0 : 1; break;      // toggles
  }
  editVal = roundf(editVal * 100.0f) / 100.0f;
}
 
void editSave() {
  switch (subIdx) {
    case S_AREA:  cfg.areaMm2 = editVal;  break;
    case S_RATED: cfg.ratedN = editVal;   break;
    case S_START: cfg.startN = editVal;   break;
    case S_DROP:  cfg.dropRatio = editVal; break;
    case S_UNITS: cfg.useKgf = editVal > 0.5f; break;
    case S_LIGHT: cfg.backlight = editVal > 0.5f; applyBacklight(); break;
  }
  cfgSave();
}
 
// ===================== Button handling =====================
void browseButton(uint8_t b) {
  if (state == LOADING) {                       // locked during a test, SELECT aborts
    if (b == B_SELECT) { armTest(); page = PG_LIVE; subIdx = 0; }
    return;
  }
  switch (b) {
    case B_RIGHT: page = (Page)((page + 1) % PG_COUNT);            subIdx = 0; break;
    case B_LEFT:  page = (Page)((page + PG_COUNT - 1) % PG_COUNT); subIdx = 0; break;
 
    case B_UP:
    case B_DOWN: {
      int d = (b == B_DOWN) ? 1 : -1;
      if (page == PG_LIVE)          { cfg.useKgf = !cfg.useKgf; cfgSave(); }
      else if (page == PG_SETTINGS) subIdx = (subIdx + S_COUNT + d) % S_COUNT;
      else                          subIdx = (subIdx + 3 + d) % 3;
      break;
    }
 
    case B_SELECT:
      if (page == PG_LIVE || page == PG_RESULT) { doTare(); page = PG_LIVE; subIdx = 0; }
      else if (page == PG_STATS)    { if (stats.n) { confirmWhat = CONF_STATS; mode = M_CONFIRM; } }
      else                          beginSetting(subIdx);
      break;
    default: break;
  }
}
 
void editButton(uint8_t b) {
  if (b == B_UP) editAdjust(1);
  else if (b == B_DOWN) editAdjust(-1);
  else if (b == B_SELECT) { editSave(); mode = M_BROWSE; }
  else if (b == B_LEFT) mode = M_BROWSE;
}
 
void calButton(uint8_t b) {
  if (b == B_LEFT) { mode = M_BROWSE; return; }
  if (mode == M_CAL_UNLOAD) {
    if (b == B_SELECT) {
      lcdRow(0, "Taring..."); lcdRow(1, "");
      scale.tare(20);
      mode = M_CAL_MASS;
    }
    return;
  }
  // M_CAL_MASS
  if (b == B_UP || b == B_DOWN) {
    long step = 10L * holdMult;
    long m = (long)calMassG + ((b == B_UP) ? step : -step);
    if (m < 10) m = 10;
    if (m > 60000) m = 60000;
    calMassG = (uint16_t)m;
  } else if (b == B_SELECT) {
    lcdRow(0, "Measuring..."); lcdRow(1, "");
    long counts = scale.get_value(20);                 // offset-corrected raw counts
    if (labs(counts) < 200) { flash("No load seen!", "Hang the mass", 1800); return; }
    cfg.calFactor = counts / ((calMassG / 1000.0f) * G);
    scale.set_scale(cfg.calFactor);
    cfgSave();
    armTest();
    flash("Calibrated!", "Saved to memory", 1500);
    mode = M_BROWSE;
  }
}
 
void confirmButton(uint8_t b) {
  if (b == B_SELECT) {
    if (confirmWhat == CONF_STATS) {
      stats.reset();
    } else {
      cfg = CFG_DEFAULTS; cfgSave();
      scale.set_scale(cfg.calFactor);
      applyBacklight();
    }
    flash("Done", "", 700);
  }
  if (b != B_NONE) mode = M_BROWSE;                    // any button leaves; only SELECT confirms
}
 
void handleButton(uint8_t b) {
  switch (mode) {
    case M_BROWSE:     browseButton(b);  break;
    case M_EDIT:       editButton(b);    break;
    case M_CAL_UNLOAD:
    case M_CAL_MASS:   calButton(b);     break;
    case M_CONFIRM:    confirmButton(b); break;
  }
}
 
// ===================== Rendering =====================
void renderLive() {
  char v[16], p[16], l1[17], l2[9];
  const char* label = (state == IDLE) ? "READY" : (state == BROKEN) ? "BROKEN" : "LOADING";
  if (state == LOADING && filtered > cfg.ratedN * OVERLOAD_FRAC) label = "!LIMIT!";
  fmtForce(v, filtered);
  fmtForce(p, peakN);
  snprintf_P(l1, 17, PSTR("%-7s%9s"), label, v);
  lcdRow(0, l1);
  snprintf_P(l2, 9, PSTR("Pk%-6s"), p);
  lcdField(0, 1, l2, 8);
  drawBar(8, 1, 8, (cfg.ratedN > 0) ? filtered / cfg.ratedN : 0);
}
 
void renderResult() {
  char l1[17], l2[17], t[16], a[16], b[16];
  if (!hasResult) { lcdRow(0, "Last test"); lcdRow(1, "No result yet"); return; }
  snprintf_P(t, 16, PSTR("Test #%u"), testNo);
  snprintf_P(l1, 17, PSTR("%-13s%u/3"), t, subIdx + 1);
  if (subIdx == 0) {
    dtostrf(lastPeak, 1, 1, a); dtostrf(lastPeak / G, 1, 2, b);
    snprintf_P(l2, 17, PSTR("%sN  %skgf"), a, b);
  } else if (subIdx == 1) {
    dtostrf(lastTime, 1, 1, a); dtostrf(lastRate, 1, 1, b);
    snprintf_P(l2, 17, PSTR("%ss %sN/s"), a, b);
  } else {
    dtostrf(lastStress, 1, 2, a); dtostrf(cfg.areaMm2, 1, 1, b);
    snprintf_P(l2, 17, PSTR("%sMPa @%smm2"), a, b);
  }
  lcdRow(0, l1); lcdRow(1, l2);
}
 
void renderStats() {
  char l1[17], l2[17], a[16], b[16];
  if (stats.n == 0) { lcdRow(0, "Batch stats"); lcdRow(1, "No results yet"); return; }
  snprintf_P(l1, 17, PSTR("Batch n=%-2u   %u/3"), stats.n, subIdx + 1);
  if (subIdx == 0) {
    dtostrf(stats.mean, 1, 1, a);
    snprintf_P(l2, 17, PSTR("Mean %sN"), a);
  } else if (subIdx == 1) {
    dtostrf(stats.sd(), 1, 1, a); dtostrf(stats.cov(), 1, 1, b);
    snprintf_P(l2, 17, PSTR("SD %sN CoV %s%%"), a, b);
  } else {
    dtostrf(stats.mn, 1, 1, a); dtostrf(stats.mx, 1, 1, b);
    snprintf_P(l2, 17, PSTR("Rng %s-%sN"), a, b);
  }
  lcdRow(0, l1); lcdRow(1, l2);
}
 
void renderSettings() {
  char l1[17], l2[17], name[16], val[16];
  snprintf_P(l1, 17, PSTR("Settings %u/%u"), subIdx + 1, (uint8_t)S_COUNT);
  settingName(subIdx, name);
  fmtSetting(subIdx, settingValue(subIdx), val);
  snprintf_P(l2, 17, PSTR(">%-9s%-6s"), name, val);
  lcdRow(0, l1); lcdRow(1, l2);
}
 
void render() {
  char l1[17], l2[17], name[16], val[16];
  switch (mode) {
    case M_EDIT:
      settingName(subIdx, name);
      fmtSetting(subIdx, editVal, val);
      snprintf_P(l1, 17, PSTR("Edit %s"), name);
      snprintf_P(l2, 17, PSTR("%-10sSEL=ok"), val);
      lcdRow(0, l1); lcdRow(1, l2);
      return;
    case M_CAL_UNLOAD:
      lcdRow(0, "Calibrate 1/2"); lcdRow(1, "Unload, SEL=go");
      return;
    case M_CAL_MASS:
      snprintf_P(l2, 17, PSTR("%u g   SEL=ok"), calMassG);
      lcdRow(0, "Hang mass 2/2"); lcdRow(1, l2);
      return;
    case M_CONFIRM:
      lcdRow(0, (confirmWhat == CONF_STATS) ? "Clear stats?" : "Factory reset?");
      lcdRow(1, "SEL=yes  other=no");
      return;
    default: break;
  }
  switch (page) {
    case PG_LIVE:     renderLive();     break;
    case PG_RESULT:   renderResult();   break;
    case PG_STATS:    renderStats();    break;
    case PG_SETTINGS: renderSettings(); break;
    default: break;
  }
}
 
// ===================== Arduino =====================
void setup() {
  Serial.begin(115200);
  cfgLoad();
  stats.reset();
 
  lcd.begin(16, 2);
  loadBarChars();
  applyBacklight();
  flash("Hook Tester v3.0", "Starting...", 900);
 
  scale.begin(HX_DOUT, HX_SCK);
  scale.set_scale(cfg.calFactor);
  doTare();
  render();
}
 
void loop() {
  bool repeat = (mode == M_EDIT || mode == M_CAL_MASS);
  uint8_t b = pollButton(repeat);
  if (b != B_NONE) { handleButton(b); render(); }
 
  if (scale.is_ready()) {
    filtered = filterUpdate(scale.get_units(1));
    if (mode == M_BROWSE) runTest(filtered, millis());   // never trigger a test mid-calibration
    if (SERIAL_PLOT) {
      Serial.print(F("Force_N:"));  Serial.print(filtered, 2);
      Serial.print(F(",Peak_N:"));  Serial.print(peakN, 2);
      Serial.print(F(",Limit_N:")); Serial.println(cfg.ratedN, 1);
    }
  }
 
  static unsigned long tLcd = 0;
  if (millis() - tLcd >= LCD_REFRESH_MS) { tLcd = millis(); render(); }
}
 
