/* POWER (Lights) — binary protocol @ 9600
   Presence by resistance on A1/A2 (no impulses). Divider: 10k(top)+4.7k(bottom).
   Current is measured & reported ONLY when ARMED (clamped >=0, continuous even during fire).
   DIAG button on DIAG_BTN (active-low).
     While held: ignore master, force outputs OFF, wait DIAG_OFF_MS,
     blink both LEDs 3x, then show presence: LED_A on if A present,
     LED_B on if B present, until release.

   Features:
     - KEY on D4 (active-low). Missing key → SAFE, ignore commands, clear presence & faults.
     - Presence bits: b5=A, b6=B (cached).
     - 10 s output cutoff latch until button release.
     - Overcurrent / short-circuit protection with per-lane lockout.
     - Per-lane peak current stored and shown on OLED in SHORT state.
     - OLED shows "VBat:xx.xV link: ok/--- [SAFE]".

   Protocol:
     M->P (6B):  AA 55 [Type] [Seq] [Bits] [CRC8]
       Type: 0x01=state, 0x02=state+poll
       Bits: b0=ARM_A, b1=START_A, b2=ARM_B, b3=START_B

     P->M (9B):  55 AA 81 [SeqEcho] [Bits] [VBATx10] [IAx10] [IBx10] [CRC8]
       Bits: b0=ARM_A_seen, b1=ON_A, b2=ARM_B_seen, b3=ON_B,
             b4=KEY_OK (safety key present),
             b5=PRES_A, b6=PRES_B,
             b7=FAULT_ANY (any lane overcurrent/short fault)
*/

#include <SoftwareSerial.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#ifdef ARDUINO_ARCH_AVR
  #include <avr/wdt.h>
#endif

// ---------- OLED ----------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
Adafruit_SSD1306 pwrDisplay(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
bool hasDisplay=false;
uint32_t lastOledMs=0;
const uint16_t OLED_MIN_PERIOD_MS = 80;   // minimum time between OLED flushes
const uint16_t OLED_MAX_FLUSH_MS  = 60;   // if flush takes >60 ms → disable OLED

// --- DIAG timing ---
const uint16_t DIAG_OFF_MS    = 1500;  // blackout duration before presence test
const uint16_t DIAG_BLINK_MS  = 320;   // slow blink period for DIAG feedback

// ---------- Pins ----------
// RS-485 transceiver control + serial soft UART pins
const uint8_t RS_DE_RE = 2;     // MAX485 DE+RE (direction enable)
const uint8_t RS_RX    = 10;    // MAX485 RO → SoftwareSerial RX
const uint8_t RS_TX    = 11;    // MAX485 DI ← SoftwareSerial TX

// Output MOSFET gates (igniter channels)
const uint8_t MOSFET_A = 3;
const uint8_t MOSFET_B = 5;

// ACS712 current sensor analog pins
const uint8_t ACS_A    = A3;      // lane A
const uint8_t ACS_B    = A7;      // lane B

// Battery measurement ADC pin (high-value divider from ignition battery)
const uint8_t VBAT_PIN = A0;

// Lane indicator LEDs (A/B)
const uint8_t LED_A    = 9;
const uint8_t LED_B    = 12;

// Safety key pin (active-low → GND = key present)
const uint8_t KEY_PIN  = 4;

// Igniter presence sensing nodes (10k / 4.7k resistor divider to GND)
const uint8_t SENSE_A  = A1;      // lane A presence sense
const uint8_t SENSE_B  = A2;      // lane B presence sense

// Diagnostic mode button (active-low)
const uint8_t DIAG_BTN = 8;

// ---------- Serial ----------
#define RS485_BAUD 9600
SoftwareSerial rs485(RS_RX, RS_TX);

// ---------- Timing ----------
const uint16_t LINK_TIMEOUT_MS = 300;   // Master link timeout
const uint16_t FAST_BLINK_MS   = 120;   // Fast blink period for firing LEDs
const uint32_t FIRE_MAX_MS     = 10000; // 10 s hard cutoff per lane

const uint16_t DE_PRE_US       = 20;    // RS-485 turnaround
const uint16_t DE_POST_US      = 300;

// Presence sampling
const uint16_t PRESENCE_PERIOD_MS = 1000;   // presence sample every 1s

// ---------- ACS712 / Current sensing ----------
const float ACS_SENS_VPA  = 0.066f;          // 185 mV/A for ACS712-30A
const float NOISE_A       = 0.05f;           // ignore currents below this value
const float ADC_V_PER_LSB = 5.0f/1023.0f;    // ADC resolution with 5V reference

// ---------- Overcurrent / short-circuit protection ----------
// Tune OC_LIMIT_A based on real igniter current and battery.
const float OC_LIMIT_A       = 3.0f;         // Amps threshold for overcurrent
const uint8_t OC_DEBOUNCE_N  = 3;            // consecutive samples over limit
const uint32_t OC_LOCK_MS    = 10000UL;      // lockout after fault, in ms

// ---- Presence decision (resistance-based method) ----
// These are only for Vbat calculation from VBAT_PIN divider.
const float R_TOP_OHMS    = 10000.0f;
const float R_BOTTOM_OHMS = 4700.0f;
const float DIV_RATIO_10K_4K7 = R_BOTTOM_OHMS / (R_TOP_OHMS + R_BOTTOM_OHMS); // ~0.32

// Presence thresholds for new high-side relay + Rtest topology.
// Here ratio = Vsense / Vbat (see senseRatio()).
// With igniter present: ratio is very small (near 0).
// With igniter open:    ratio is significantly larger.
const float PRES_ASSERT_MAX = 0.03f;  // assert presence if ratio <= 3%
const float PRES_CLEAR_MIN  = 0.08f;  // clear presence if ratio >= 8%

const uint8_t PRES_DEBOUNCE_N = 3;

// ---------- State per lane ----------
struct Lane {
  uint8_t mosfetPin, acsPin, sensePin;

  bool arm=false;          // Master ARM state for this lane
  bool on=false;           // MOSFET gate is ON
  bool startDown=false;    // START command is active
  bool fireTimeout=false;  // 10 s safety latch
  uint32_t tOn=0;          // time MOSFET was turned ON

  // Presence detection (resistance-based)
  bool presence=false;         // final presence state
  uint8_t presenceScore=0;     // hysteresis counter
  uint32_t tPresence=0;        // last presence sample time

  // ACS712 zero offset
  float adcZero=512.0f;

  // Overcurrent / short-circuit protection
  bool faultOC=false;          // fault latched (short/overcurrent)
  uint8_t ocScore=0;           // consecutive over-limit counter
  uint32_t faultUntil=0;       // time until which lane remains locked
  float faultPeakA=0.0f;       // peak current observed during fault (for UI/telemetry)
};

Lane L[2];   // L[0] = lane A, L[1] = lane B

// Time tracking & link monitoring
uint32_t lastRxGoodMs=0;
uint32_t lastBlinkMs=0;
bool blink=false;
uint8_t lastSeq=0;

bool keyPresent=false;     // physical safety key
uint8_t vbat_x10=0, ia_x10=0, ib_x10=0;

inline bool linkFresh(){ return (millis()-lastRxGoodMs) < LINK_TIMEOUT_MS; }

// ---------- CRC-8 Dallas/Maxim ----------
uint8_t crc8(const uint8_t* d, uint8_t len){
  uint8_t c=0;
  for(uint8_t i=0;i<len;i++){
    uint8_t in=d[i];
    for(uint8_t b=0;b<8;b++){
      uint8_t mix=(c ^ in) & 0x01;
      c >>= 1;
      if(mix) c ^= 0x8C;
      in >>= 1;
    }
  }
  return c;
}

// ---------- RS-485 TX ----------
inline void rsWrite(const uint8_t* buf, uint8_t n){
  digitalWrite(RS_DE_RE, HIGH);
  delayMicroseconds(DE_PRE_US);
  rs485.write(buf, n);
  rs485.flush();
  delayMicroseconds(DE_POST_US);
  digitalWrite(RS_DE_RE, LOW);
}

// ---------- Outputs ----------
inline void mosfetOff(Lane &x){ digitalWrite(x.mosfetPin, LOW); x.on=false; }
inline void mosfetOn (Lane &x){ digitalWrite(x.mosfetPin, HIGH); x.on=true; x.tOn=millis(); }

// ---------- Helpers ----------
int analogReadMedian5(uint8_t pin){
  int v[5];
  for(int i=0;i<5;i++){
    v[i]=analogRead(pin);
    delayMicroseconds(80);
  }
  for(int i=0;i<4;i++)
    for(int j=i+1;j<5;j++)
      if(v[j]<v[i]){ int t=v[i]; v[i]=v[j]; v[j]=t; }
  return v[2];
}

void acsAutoZero(Lane &x, uint16_t N=200){
  long s = 0;
  for(uint16_t i=0;i<N;i++){
    s += analogRead(x.acsPin);
    delayMicroseconds(120);
  }
  x.adcZero = (float)s / (float)N;
}

void trackZeroDrift(Lane &x){
  // Do not update zero while actively driving the igniter
  if (x.arm && x.on) return;
  const float alpha = 0.01f;
  int adc = analogReadMedian5(x.acsPin);
  x.adcZero = (1.0f-alpha)*x.adcZero + alpha*(float)adc;
}

float adcToAmpsWithZero(int adc, float zero){
  float volts = (adc - zero) * ADC_V_PER_LSB;
  float amps  = volts / ACS_SENS_VPA;
  if (amps < 0) amps = 0;  // clamp negatives
  if (amps > -NOISE_A && amps < NOISE_A) amps = 0.0f;
  return amps;
}

float readACS_lane(const Lane &x){
  int a = analogReadMedian5(x.acsPin);
  return adcToAmpsWithZero(a, x.adcZero);
}

// ---------- VBat helper ----------
float readVbat(){
  int vb_raw = analogReadMedian5(VBAT_PIN);
  float v_sense = vb_raw * ADC_V_PER_LSB;        // voltage at A0 (after divider)
  float vbat    = v_sense / DIV_RATIO_10K_4K7;   // undo divider to get real battery voltage
  return vbat;
}

// ---------- Telemetry ----------
void refreshTelemetry(){
  // Battery
  float vbat = readVbat();
  vbat_x10   = (uint8_t) constrain((int)(vbat*10.0f + 0.5f), 0, 255);

  float ia = 0.0f;
  float ib = 0.0f;

  // For faulted lanes, report peak current instead of live reading.
  // For normal lanes, report live current while ARMED.
  if (L[0].faultOC) {
    ia = L[0].faultPeakA;
  } else if (L[0].arm) {
    ia = readACS_lane(L[0]);
  }

  if (L[1].faultOC) {
    ib = L[1].faultPeakA;
  } else if (L[1].arm) {
    ib = readACS_lane(L[1]);
  }

  ia_x10 = (uint8_t) constrain((int)(ia*10.0f + 0.5f), 0, 255);
  ib_x10 = (uint8_t) constrain((int)(ib*10.0f + 0.5f), 0, 255);
}

// ---------- Presence helper ----------
float senseRatio(uint8_t sensePin){
  int s_raw  = analogReadMedian5(sensePin);
  int vb_raw = analogReadMedian5(VBAT_PIN);
  if (vb_raw <= 0) return 0.0f;
  float ratio = (float)s_raw * DIV_RATIO_10K_4K7 / (float)vb_raw;  // Vsense/Vbat
  return ratio;
}

// ---- RX (Master frames): AA 55 Type Seq Bits CRC ----
enum RxState { RS_WAIT_AA, RS_WAIT_55, RS_PAYLOAD, RS_CRC };
RxState rxState=RS_WAIT_AA;
uint8_t rxBuf[3]; // Type, Seq, Bits
uint8_t rxIdx=0;

// Apply decoded master frame
void applyMasterFrame(uint8_t type, uint8_t seq, uint8_t bits){
  lastSeq = seq;
  lastRxGoodMs = millis();

  bool armA = bits & 0x01;
  bool stA  = bits & 0x02;
  bool armB = bits & 0x04;
  bool stB  = bits & 0x08;

  if (!keyPresent){
    // Key missing: force everything SAFE and clear presence & faults
    for (uint8_t i=0;i<2;i++){
      L[i].arm=false;
      L[i].startDown=false;
      L[i].fireTimeout=false;
      if(L[i].on) mosfetOff(L[i]);

      L[i].presence=false;
      L[i].presenceScore=0;
      L[i].tPresence=0;

      L[i].faultOC=false;
      L[i].ocScore=0;
      L[i].faultUntil=0;
      L[i].faultPeakA=0.0f;
    }
  } else {
    static bool prevArmA=false, prevArmB=false;

    L[0].arm = armA;
    L[1].arm = armB;

    // ARM edges: reset presence and re-zero ACS
    if (L[0].arm && !prevArmA){
      L[0].presence=false;
      L[0].presenceScore=0;
      L[0].tPresence=0;
      acsAutoZero(L[0], 120);
    }
    if (!L[0].arm && prevArmA){
      L[0].presence=false;
      L[0].presenceScore=0;
      L[0].tPresence=0;
    }

    if (L[1].arm && !prevArmB){
      L[1].presence=false;
      L[1].presenceScore=0;
      L[1].tPresence=0;
      acsAutoZero(L[1], 120);
    }
    if (!L[1].arm && prevArmB){
      L[1].presence=false;
      L[1].presenceScore=0;
      L[1].tPresence=0;
    }

    prevArmA = L[0].arm;
    prevArmB = L[1].arm;

    // Dead-man + 10s latch + overcurrent lockout
    L[0].startDown = stA && L[0].arm && !L[0].fireTimeout && !L[0].faultOC;
    L[1].startDown = stB && L[1].arm && !L[1].fireTimeout && !L[1].faultOC;

    if (L[0].arm && L[0].startDown) {
      if(!L[0].on) mosfetOn(L[0]);
    } else {
      if(L[0].on) mosfetOff(L[0]);
    }

    if (L[1].arm && L[1].startDown) {
      if(!L[1].on) mosfetOn(L[1]);
    } else {
      if(L[1].on) mosfetOff(L[1]);
    }
  }

  // Reply to poll only
  if (type==0x02){
    refreshTelemetry();

    uint8_t out[9];
    out[0]=0x55;
    out[1]=0xAA;
    out[2]=0x81;
    out[3]=seq;

    uint8_t b = (L[0].arm?1:0) | (L[0].on?2:0) | (L[1].arm?4:0) | (L[1].on?8:0);

    // b4: KEY_OK = safety key present
    if (keyPresent) b |= 0x10;

    // Presence bits
    if (L[0].presence) b |= 0x20;      // b5 = PRES_A
    if (L[1].presence) b |= 0x40;      // b6 = PRES_B

    // b7: FAULT_ANY = any lane in overcurrent fault
    if (L[0].faultOC || L[1].faultOC) b |= 0x80;

    out[4]=b;
    out[5]=vbat_x10;
    out[6]=ia_x10;
    out[7]=ib_x10;
    out[8]=crc8(&out[2], 6);

    rsWrite(out, sizeof(out));
  }
}

void serviceRx(){
  while(rs485.available()){
    uint8_t c = rs485.read();
    switch(rxState){
      case RS_WAIT_AA:
        if(c==0xAA) rxState=RS_WAIT_55;
        break;
      case RS_WAIT_55:
        if(c==0x55){
          rxState=RS_PAYLOAD;
          rxIdx=0;
        } else {
          rxState=RS_WAIT_AA;
        }
        break;
      case RS_PAYLOAD:
        rxBuf[rxIdx++] = c;
        if(rxIdx==3) rxState=RS_CRC;
        break;
      case RS_CRC:{
        uint8_t crc = c;
        uint8_t calc = crc8(rxBuf, 3);
        rxState=RS_WAIT_AA;
        if(calc!=crc) break;
        uint8_t type = rxBuf[0];
        uint8_t seq  = rxBuf[1];
        uint8_t bits = rxBuf[2];
        if(type==0x01 || type==0x02) applyMasterFrame(type, seq, bits);
      } break;
    }
  }
}

// ---------- OLED ----------
void oledSelfTest(){
  if (!hasDisplay) return;
  pwrDisplay.clearDisplay();
  pwrDisplay.setTextColor(SSD1306_WHITE);
  pwrDisplay.setTextSize(1);
  pwrDisplay.setCursor(0,0);
  pwrDisplay.print("Power OLED OK");
  for (int y=14; y<30; y+=2)
    for (int x=0; x<128; x+=2) pwrDisplay.drawPixel(x, y, SSD1306_WHITE);
  pwrDisplay.display();
  delay(300);
}

void drawPwrUI_BufferOnly(){
  if (!hasDisplay) return;
  pwrDisplay.clearDisplay();
  pwrDisplay.setTextColor(SSD1306_WHITE);
  pwrDisplay.setTextSize(1);

  // Top: VBat + link status + LOCK if key missing
  pwrDisplay.setCursor(0,0);
  pwrDisplay.print("VBat:");
  pwrDisplay.print(vbat_x10/10.0f,1);
  pwrDisplay.print("V ");

  if (!keyPresent){
    pwrDisplay.print("lk:");
    pwrDisplay.print(linkFresh() ? "ok" : "--");
    pwrDisplay.print(" LOCK");
  }
  else {
    pwrDisplay.print("link:");
    pwrDisplay.print(linkFresh() ? "ok " : "---");
  }

  // Lane A line
  pwrDisplay.setCursor(0,12);
  pwrDisplay.print("A ");
  if (L[0].faultOC) {
    // Show SHORT and peak current for this lane
    pwrDisplay.print("SHORT ");
    pwrDisplay.print(L[0].faultPeakA,1);
    pwrDisplay.print("A");
  } else {
    pwrDisplay.print(L[0].arm ? "ARM " : "SAFE");
    pwrDisplay.print(L[0].on ? " [ON] " : " [  ] ");
    pwrDisplay.print("I:");
    pwrDisplay.print(ia_x10/10.0f,1);
    pwrDisplay.print("A");
  }

  // Lane B line
  pwrDisplay.setCursor(0,22);
  pwrDisplay.print("B ");
  if (L[1].faultOC) {
    pwrDisplay.print("SHORT ");
    pwrDisplay.print(L[1].faultPeakA,1);
    pwrDisplay.print("A");
  } else {
    pwrDisplay.print(L[1].arm ? "ARM " : "SAFE");
    pwrDisplay.print(L[1].on ? " [ON] " : " [  ] ");
    pwrDisplay.print("I:");
    pwrDisplay.print(ib_x10/10.0f,1);
    pwrDisplay.print("A");
  }
}

void flushOled_Guarded(){
  if (!hasDisplay) return;
  uint32_t now = millis();
  if (now - lastOledMs < OLED_MIN_PERIOD_MS) return;
  uint32_t t0 = micros();
  pwrDisplay.display();
  uint32_t dt_ms = (micros() - t0) / 1000UL;
  lastOledMs = now;
  if (dt_ms > OLED_MAX_FLUSH_MS) hasDisplay=false;
}

// ---------- DIAG mode state ----------
bool diagActive=false, diagPrev=false;
uint32_t diagT0=0;
uint8_t  diagStep=0;      // 0: blackout, 1: blink, 2: steady indication
uint8_t  diagBlinkCount=0;
uint32_t diagBlinkT=0;
bool diagPA=false, diagPB=false;  // measured presence

void enterDiag(){
  diagActive=true;
  diagStep=0;
  diagBlinkCount=0;
  diagT0=millis();
  diagBlinkT=0;

  // Force SAFE for both lanes
  for(uint8_t i=0;i<2;i++){
    L[i].startDown=false;
    L[i].arm=false;
    L[i].fireTimeout=false;
    if(L[i].on) mosfetOff(L[i]);
  }

  digitalWrite(LED_A, LOW);
  digitalWrite(LED_B, LOW);
}

void exitDiag(){
  diagActive=false;
  digitalWrite(LED_A, LOW);
  digitalWrite(LED_B, LOW);
}

void setup(){
  pinMode(RS_DE_RE, OUTPUT); digitalWrite(RS_DE_RE, LOW);
  pinMode(RS_RX, INPUT_PULLUP);
  rs485.begin(RS485_BAUD);

  pinMode(MOSFET_A, OUTPUT); digitalWrite(MOSFET_A, LOW);
  pinMode(MOSFET_B, OUTPUT); digitalWrite(MOSFET_B, LOW);
  pinMode(LED_A, OUTPUT); digitalWrite(LED_A, LOW);
  pinMode(LED_B, OUTPUT); digitalWrite(LED_B, LOW);
  pinMode(KEY_PIN, INPUT_PULLUP);
  pinMode(DIAG_BTN, INPUT_PULLUP);

  L[0].mosfetPin=MOSFET_A; L[0].acsPin=ACS_A; L[0].sensePin=SENSE_A;
  L[1].mosfetPin=MOSFET_B; L[1].acsPin=ACS_B; L[1].sensePin=SENSE_B;

  acsAutoZero(L[0], 200);
  acsAutoZero(L[1], 200);

  Wire.begin();
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT) || defined(ARDUINO_ARCH_SAMD) || defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_MEGAAVR)
  Wire.setWireTimeout(2000, true);
#endif
  hasDisplay = pwrDisplay.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (!hasDisplay) hasDisplay = pwrDisplay.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  if (hasDisplay){
    pwrDisplay.clearDisplay();
    pwrDisplay.display();
    pwrDisplay.dim(false);
    oledSelfTest();
    lastOledMs=millis();
  }

#ifdef ARDUINO_ARCH_AVR
  wdt_enable(WDTO_1S);
#endif
}

void loop(){
#ifdef ARDUINO_ARCH_AVR
  wdt_reset();
#endif

  bool diagBtn = (digitalRead(DIAG_BTN)==LOW);

  // DIAG mode edges
  if (diagBtn && !diagPrev) enterDiag();
  if (!diagBtn && diagPrev) exitDiag();
  diagPrev = diagBtn;

  if (diagActive){
    // In DIAG mode: ignore master, keep MOSFETs OFF
    if (L[0].on) mosfetOff(L[0]);
    if (L[1].on) mosfetOff(L[1]);

    uint32_t now = millis();

    if (diagStep == 0){
      // Blackout
      if (now - diagT0 >= DIAG_OFF_MS){
        float rA = senseRatio(L[0].sensePin);
        float rB = senseRatio(L[1].sensePin);

        // In the new topology, low ratio means igniter present
        diagPA = (rA <= PRES_ASSERT_MAX);
        diagPB = (rB <= PRES_ASSERT_MAX);

        diagStep = 1;
        diagBlinkCount = 0;
        diagBlinkT = now;
        blink = true;
        digitalWrite(LED_A, HIGH);
        digitalWrite(LED_B, HIGH);
      }
    } else if (diagStep == 1){
      // Blink both LEDs 3 times
      if (now - diagBlinkT >= DIAG_BLINK_MS){
        diagBlinkT = now;
        blink = !blink;
        digitalWrite(LED_A, blink ? HIGH : LOW);
        digitalWrite(LED_B, blink ? HIGH : LOW);

        if (!blink){
          diagBlinkCount++;
          if (diagBlinkCount >= 3){
            diagStep = 2;
            digitalWrite(LED_A, diagPA ? HIGH : LOW);
            digitalWrite(LED_B, diagPB ? HIGH : LOW);
          }
        }
      }
    } else {
      // Step 2: steady presence indication
    }

    // Simple DIAG OLED
    if (hasDisplay){
      float vbat = readVbat();
      vbat_x10   = (uint8_t) constrain((int)(vbat*10.0f + 0.5f), 0, 255);

      pwrDisplay.clearDisplay();
      pwrDisplay.setTextColor(SSD1306_WHITE);
      pwrDisplay.setTextSize(1);
      pwrDisplay.setCursor(0,0);
      pwrDisplay.print("VBat:");
      pwrDisplay.print(vbat_x10/10.0f,1);
      pwrDisplay.print("V DIAG");
      pwrDisplay.setCursor(0,12);
      pwrDisplay.print("A ");
      pwrDisplay.print(diagPA ? "PRESENT" : "OPEN");
      pwrDisplay.setCursor(0,22);
      pwrDisplay.print("B ");
      pwrDisplay.print(diagPB ? "PRESENT" : "OPEN");
      flushOled_Guarded();
    }

    return; // stay in DIAG
  }

  // ---- Normal mode ----

  keyPresent = (digitalRead(KEY_PIN)==LOW);
  serviceRx();

  uint32_t now = millis();

  // Link-loss OR no key: force SAFE, clear presence & faults
  if ((now - lastRxGoodMs > LINK_TIMEOUT_MS) || !keyPresent){
    for(uint8_t i=0;i<2;i++){
      if(L[i].on) mosfetOff(L[i]);
      L[i].startDown=false;
      L[i].arm=false;
      L[i].fireTimeout=false;

      L[i].presence=false;
      L[i].presenceScore=0;
      L[i].tPresence=0;

      L[i].faultOC=false;
      L[i].ocScore=0;
      L[i].faultUntil=0;
      L[i].faultPeakA=0.0f;
    }
  }

  // 10 s hard limit latch
  for(uint8_t i=0;i<2;i++){
    if(L[i].on && (now - L[i].tOn >= FIRE_MAX_MS)){
      mosfetOff(L[i]);
      L[i].fireTimeout = true;
    }
    if(!L[i].startDown) L[i].fireTimeout = false;
  }

  // Overcurrent protection & lockout with peak current tracking
  for (uint8_t i=0; i<2; i++) {
    Lane &x = L[i];

    // Clear fault when lockout time is over and START is released.
    // Keep faultPeakA so Master can still show peak value.
    if (x.faultOC && !x.startDown && x.faultUntil != 0) {
      if ((int32_t)(now - x.faultUntil) >= 0) {
        x.faultOC    = false;
        x.ocScore    = 0;
        x.faultUntil = 0;
        // faultPeakA is intentionally kept
      }
    }

    if (x.faultOC) continue;

    // Check current only when armed and either ON or START requested
    if (x.arm && (x.on || x.startDown)) {
      float I   = readACS_lane(x);

      // Track highest observed current while active
      if (I > x.faultPeakA) x.faultPeakA = I;

      bool over = (I > OC_LIMIT_A);

      if (over && x.ocScore < OC_DEBOUNCE_N) x.ocScore++;
      if (!over && x.ocScore > 0)           x.ocScore--;

      if (x.ocScore >= OC_DEBOUNCE_N) {
        // Confirmed overcurrent / short
        mosfetOff(x);
        x.startDown  = false;
        x.faultOC    = true;
        x.faultUntil = now + OC_LOCK_MS;
      }
    }
  }

  // Keep ACS zero fresh when not driving
  trackZeroDrift(L[0]);
  trackZeroDrift(L[1]);

  // Presence sampling: continuous, independent of ARM,
  // uses ratio thresholds and debounce to decide igniter presence.
  for (uint8_t i=0;i<2;i++){
    Lane &x = L[i];
    if (now - x.tPresence >= PRESENCE_PERIOD_MS){
      x.tPresence = now;
      float r = senseRatio(x.sensePin); // Vsense/Vbat

      // In the new topology, smaller ratio means "igniter present"
      bool pass = x.presence ? (r <= PRES_CLEAR_MIN)  // keep presence while ratio remains low
                             : (r <= PRES_ASSERT_MAX); // assert presence when ratio becomes low

      if (pass && x.presenceScore < PRES_DEBOUNCE_N) x.presenceScore++;
      if (!pass && x.presenceScore > 0)             x.presenceScore--;
      x.presence = (x.presenceScore >= PRES_DEBOUNCE_N);
    }
  }

  // LED patterns:
  // SAFE: off
  // ARMED idle: solid
  // FIRING: fast blink
  // FAULT: double flash pattern
  if(now - lastBlinkMs >= FAST_BLINK_MS){
    lastBlinkMs=now;
    blink=!blink;
  }

  auto faultBlink = [&](uint32_t tNow) -> bool {
    // 600 ms period: ON 0–100, OFF 100–200, ON 200–300, OFF 300–600
    uint32_t t = tNow % 600UL;
    return (t < 100UL) || (t >= 200UL && t < 300UL);
  };

  auto driveLed = [&](const Lane& x, uint8_t pin){
    if(!x.arm){
      digitalWrite(pin, LOW);
      return;
    }

    if (x.faultOC) {
      digitalWrite(pin, faultBlink(now) ? HIGH : LOW);
    }
    else if (x.on || x.startDown) {
      digitalWrite(pin, blink ? HIGH : LOW);
    }
    else {
      digitalWrite(pin, HIGH);
    }
  };

  driveLed(L[0], LED_A);
  driveLed(L[1], LED_B);

  // UI
  if(hasDisplay){
    refreshTelemetry();
    drawPwrUI_BufferOnly();
    flushOled_Guarded();
  }
}
