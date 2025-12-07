/* MASTER (Remote) — binary protocol @ 9600, OLED + LEDs + safety
   Pins:
     RS485 DE/RE=D2, RO->D10 (RX), DI<-D11 (TX)
     START_A=D7 (BTN_A), START_B=D9 (BTN_B)  (active-low)
     ARM_A  =D4, ARM_B  =D5 (active-low)
     Fire LEDs: A->D6, B->D8
     Local battery (3.7V) -> A0 via 100k/100k divider

   Protocol:
     M->P (6B): AA 55 [Type] [Seq] [Bits] [CRC8]
       Type: 0x01=state, 0x02=state+poll
       Bits: b0=ARM_A, b1=START_A, b2=ARM_B, b3=START_B

     P->M (9B): 55 AA 81 [SeqEcho] [Bits] [VBATx10] [IAx10] [IBx10] [CRC8]
       Bits: b0=ARM_A_seen, b1=ON_A, b2=ARM_B_seen, b3=ON_B,
             b4=KEY_OK (safety key present),
             b5=PRES_A, b6=PRES_B,
             b7=FAULT_ANY (any lane fault/short)

   In FAULT mode, PowerModule sends peak currents in IA/IB fields.
   Master displays them as Ipk:x.x.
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
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
bool hasDisplay=false;
uint32_t lastOledMs=0;
const uint16_t OLED_MIN_PERIOD_MS = 80;
const uint16_t OLED_MAX_FLUSH_MS  = 80;

// ---------- Pins ----------
const uint8_t RS_DE_RE = 2;   // MAX485 DE+RE control pin
const uint8_t RS_RX    = 10;  // SoftwareSerial RX from MAX485 RO
const uint8_t RS_TX    = 11;  // SoftwareSerial TX to MAX485 DI

// Inputs
const uint8_t BTN_A    = 7;   // START A (active-low)
const uint8_t BTN_B    = 9;   // START B (active-low)
const uint8_t ARM_A    = 4;   // ARM A (active-low)
const uint8_t ARM_B    = 5;   // ARM B (active-low)

// LEDs
const uint8_t LED_A    = 6;   // Channel A LED indicator
const uint8_t LED_B    = 8;   // Channel B LED indicator

// Local battery (3.7V Li-ion via 100k/100k divider)
const uint8_t VBAT_RMT_PIN = A0;

// ---------- Serial ----------
#define RS485_BAUD 9600
SoftwareSerial rs485(RS_RX, RS_TX);

// ---------- Timing ----------
const uint16_t TX_PERIOD_MS   = 50;
const uint16_t POLL_PERIOD_MS = 300;
const uint16_t LINK_FRESH_MS  = 500;
const uint16_t FAST_BLINK_MS  = 120;
const uint16_t DE_PRE_US      = 20;
const uint16_t DE_POST_US     = 1200;
const uint32_t FIRE_MAX_MS    = 10000UL;

// ---------- State ----------
volatile uint32_t lastRxMs = 0;

uint32_t lastTxMs=0, lastPollMs=0, lastBlinkMs=0, lastStatusMs=0;
uint32_t tRate=0;
uint16_t rxCount=0, rxCountLast=0;
bool blink=false;
uint8_t seq=0;

// Status from Power
bool armA_seen=false, onA=false, armB_seen=false, onB=false;
bool key_ok=false, presA=false, presB=false;
bool faultAny=false;

uint8_t vbat_x10=0, ia_x10=0, ib_x10=0;

// Safety: START only valid if START was released after arming
bool okToIgniteA=false;
bool okToIgniteB=false;
bool prevArmA=false;
bool prevArmB=false;

// Master-side fire timeouts
bool m_fireTimeoutA=false;
bool m_fireTimeoutB=false;
uint32_t m_tStartA=0;
uint32_t m_tStartB=0;
bool prevDesiredA=false;
bool prevDesiredB=false;

inline bool linkFresh(){ return (millis()-lastStatusMs) < LINK_FRESH_MS; }

// --- Remote battery read (A0 via 100k/100k divider) ---
float readRemoteVbatCal() {
  // Measure Vcc via internal 1.1V reference
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1); // Vref=Vcc, input=1.1V
  delay(2);
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  uint16_t adc = ADC;
  if (!adc) return 0;
  float vcc = (1.1f * 1023.0f) / adc;     // board Vcc in volts

  // Read battery through 100k/100k divider on A0
  analogRead(VBAT_RMT_PIN);
  delayMicroseconds(150);
  int raw = analogRead(VBAT_RMT_PIN);
  float v_pin = raw * vcc / 1023.0f;
  return v_pin * 2.0f;                    // divider gain
}

// CRC-8 Dallas/Maxim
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

inline void rsWrite(const uint8_t* buf, uint8_t n){
  digitalWrite(RS_DE_RE, HIGH);
  delayMicroseconds(DE_PRE_US);
  rs485.write(buf, n);
  rs485.flush();
  delayMicroseconds(DE_POST_US);
  digitalWrite(RS_DE_RE, LOW);
}

void sendMasterFrame(bool poll, bool armA_sw, bool startA_ok, bool armB_sw, bool startB_ok){
  uint8_t buf[6];
  buf[0]=0xAA; buf[1]=0x55;
  buf[2]= poll ? 0x02 : 0x01;
  buf[3]= seq++;
  uint8_t bits = (armA_sw?1:0) | (startA_ok?2:0) | (armB_sw?4:0) | (startB_ok?8:0);
  buf[4]= bits;
  buf[5]= crc8(&buf[2], 3);
  rsWrite(buf, sizeof(buf));
}

// ----- Status RX from Power -----
enum RxState { RS_WAIT_55, RS_WAIT_AA, RS_PAYLOAD, RS_CRC };
RxState rxState=RS_WAIT_55;
uint8_t rxBuf[6]; uint8_t rxIdx=0;

void serviceRx(){
  while(rs485.available()){
    uint8_t c = rs485.read();
    lastRxMs = millis();
    switch(rxState){
      case RS_WAIT_55:
        if(c==0x55){
          rxState=RS_WAIT_AA;
          rxIdx=0;
        }
        break;
      case RS_WAIT_AA:
        if(c==0xAA){
          rxState=RS_PAYLOAD;
          rxIdx=0;
        } else {
          rxState=RS_WAIT_55;
        }
        break;
      case RS_PAYLOAD:
        rxBuf[rxIdx++] = c;
        if(rxIdx==6) rxState=RS_CRC;
        break;
      case RS_CRC:{
        uint8_t crc = c;
        uint8_t calc = crc8(rxBuf, 6);
        rxState=RS_WAIT_55;
        if(calc!=crc) break;
        if(rxBuf[0]==0x81){
          uint8_t bits = rxBuf[2];
          armA_seen = bits & 0x01;
          onA       = bits & 0x02;
          armB_seen = bits & 0x04;
          onB       = bits & 0x08;
          key_ok    = bits & 0x10;
          presA     = bits & 0x20;
          presB     = bits & 0x40;
          faultAny  = bits & 0x80;

          vbat_x10  = rxBuf[3];
          ia_x10    = rxBuf[4];
          ib_x10    = rxBuf[5];

          lastStatusMs = millis();
          rxCount++;
        }
      } break;
    }
  }
}

// ---------- OLED ----------
void oledSelfTest(){
  if (!hasDisplay) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0,0);
  display.print("Master OLED OK");
  for (int y=18; y<62; y+=2)
    for (int x=0; x<128; x+=2) display.drawPixel(x, y, SSD1306_WHITE);
  display.display();
  delay(300);
}

void drawUI_BufferOnly(){
  if (!hasDisplay) return;

  // RX rate (frames per second from Power)
  if (millis()-tRate >= 1000){
    tRate=millis();
    rxCountLast=rxCount;
    rxCount=0;
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  // Top line: ignition battery (from Power) + local battery + status marker
  display.setCursor(0,0);
  display.print("Ign:");
  display.print(vbat_x10/10.0f,1);
  display.print("V  ");

  float vbatLocal = readRemoteVbatCal();
  display.print("Bat:");
  display.print(vbatLocal,1);
  display.print("V ");

  // Link / fault marker on the right:
  //  '*' – link OK, no fault
  //  'F' – link OK, FAULT_ANY reported
  //  '!' – link stale
  if (!linkFresh()) {
    display.write('!');
  } else if (faultAny) {
    display.write('F');
  } else {
    display.write('*');
  }

  // If any fault is active, show compact FAULT lines without Ipk/OK
  if (faultAny) {
    // Lane A: "A:FAULT [  ] 12.3A !"
    display.setCursor(0,16);
    display.print("A:FAULT [  ] ");
    display.print(ia_x10/10.0f,1);
    display.print("A !");

    // Lane B: "B:FAULT [  ] 12.3A !"
    display.setCursor(0,32);
    display.print("B:FAULT [  ] ");
    display.print(ib_x10/10.0f,1);
    display.print("A !");

  } else {
    // Normal (non-fault) layout with ARM/SAFE, current and presence status

    // Lane A
    display.setCursor(0,16);
    display.print("A:");
    if (!key_ok) {
      display.print("LOCK ");
    } else {
      display.print(armA_seen ? "ARM " : "SAFE");
    }
    display.print(" ");
    display.print(onA ? "[ON]" : "[  ]");
    display.print(" I:");
    display.print(ia_x10/10.0f,1);
    display.print("(");
    display.print(presA ? "OK" : "--");
    display.print(")");

    // Lane B
    display.setCursor(0,32);
    display.print("B:");
    if (!key_ok) {
      display.print("LOCK ");
    } else {
      display.print(armB_seen ? "ARM " : "SAFE");
    }
    display.print(" ");
    display.print(onB ? "[ON]" : "[  ]");
    display.print(" I:");
    display.print(ib_x10/10.0f,1);
    display.print("(");
    display.print(presB ? "OK" : "--");
    display.print(")");
  }

  // Footer: Age:#### RX:##  mm:ss
  display.setCursor(0, 52);
  display.print(F("Age:"));
  unsigned long age = millis() - lastStatusMs;
  if (age > 9999) age = 9999;
  if (age < 10) display.print("000");
  else if (age < 100) display.print("00");
  else if (age < 1000) display.print("0");
  display.print(age);

  display.print(F(" RX:"));
  if (rxCountLast < 10) display.print("0");
  display.print(rxCountLast);
  display.print(F("  "));

  uint32_t s = millis() / 1000;
  uint8_t m = (s / 60) % 60;
  uint8_t sc = s % 60;
  if (m < 10) display.print("0");
  display.print(m);
  display.print(F(":"));
  if (sc < 10) display.print("0");
  display.print(sc);
}

void flushOled_Guarded(){
  if (!hasDisplay) return;
  if (millis() - lastRxMs < 10) return; // avoid collisions when RS-485 is busy

  uint32_t now = millis();
  if (now - lastOledMs < OLED_MIN_PERIOD_MS) return;

  uint32_t t0 = micros();
  display.display();
  uint32_t dt_ms = (micros() - t0) / 1000UL;
  lastOledMs = now;

  if (dt_ms > OLED_MAX_FLUSH_MS) hasDisplay=false;
}

void setup(){
  pinMode(RS_DE_RE, OUTPUT); digitalWrite(RS_DE_RE, LOW);
  pinMode(RS_RX, INPUT_PULLUP);
  rs485.begin(RS485_BAUD);

  pinMode(BTN_A, INPUT_PULLUP);
  pinMode(BTN_B, INPUT_PULLUP);
  pinMode(ARM_A, INPUT_PULLUP);
  pinMode(ARM_B, INPUT_PULLUP);
  pinMode(LED_A, OUTPUT); digitalWrite(LED_A, LOW);
  pinMode(LED_B, OUTPUT); digitalWrite(LED_B, LOW);
  pinMode(LED_BUILTIN, OUTPUT);

  Wire.begin();
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT) || defined(ARDUINO_ARCH_SAMD) || defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_MEGAAVR)
  Wire.setWireTimeout(2000, true);
#endif
  hasDisplay = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (!hasDisplay) hasDisplay = display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  if (hasDisplay){
    display.clearDisplay();
    display.display();
    display.dim(false);
    oledSelfTest();
    lastOledMs = millis();
  }

#ifdef ARDUINO_ARCH_AVR
  wdt_enable(WDTO_1S);
#endif
}

void loop(){
#ifdef ARDUINO_ARCH_AVR
  wdt_reset();
#endif

  serviceRx();

  uint32_t now = millis();

  // Heartbeat on built-in LED
  static uint32_t tHB=0;
  if(now - tHB >= 500){
    tHB=now;
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }

  // Read inputs (active-low)
  bool armA_sw    = (digitalRead(ARM_A)==LOW);
  bool armB_sw    = (digitalRead(ARM_B)==LOW);
  bool startA_btn = (digitalRead(BTN_A)==LOW);
  bool startB_btn = (digitalRead(BTN_B)==LOW);

  // Safety: require START release after arming
  if (armA_sw && !prevArmA) { okToIgniteA = !startA_btn; }
  if (!armA_sw)             { okToIgniteA = false; }
  if (!startA_btn)          { okToIgniteA = armA_sw; }

  if (armB_sw && !prevArmB) { okToIgniteB = !startB_btn; }
  if (!armB_sw)             { okToIgniteB = false; }
  if (!startB_btn)          { okToIgniteB = armB_sw; }

  prevArmA=armA_sw;
  prevArmB=armB_sw;

  // Desired START, block if key missing or fault active
  bool desiredA = armA_sw && startA_btn && okToIgniteA && key_ok && !faultAny;
  bool desiredB = armB_sw && startB_btn && okToIgniteB && key_ok && !faultAny;

  // Master-side fire timeout (10 s)
  if (desiredA && !prevDesiredA) m_tStartA = now;
  if (desiredB && !prevDesiredB) m_tStartB = now;

  if (desiredA && !m_fireTimeoutA && (now - m_tStartA >= FIRE_MAX_MS))
    m_fireTimeoutA = true;
  if (desiredB && !m_fireTimeoutB && (now - m_tStartB >= FIRE_MAX_MS))
    m_fireTimeoutB = true;

  // Releasing START clears local timeout latches
  if (!startA_btn) m_fireTimeoutA = false;
  if (!startB_btn) m_fireTimeoutB = false;

  bool startA_ok = desiredA && !m_fireTimeoutA;
  bool startB_ok = desiredB && !m_fireTimeoutB;

  prevDesiredA = desiredA;
  prevDesiredB = desiredB;

  // Blink state for normal firing animation
  if(now - lastBlinkMs >= FAST_BLINK_MS){
    lastBlinkMs=now;
    blink=!blink;
  }

  // LEDs:
  // - If link stale, key missing, or fault: turn off channel LEDs (system locked/fault)
  // - Otherwise: solid when armed, blink while pressed/ON
  if (!linkFresh() || !key_ok || faultAny) {
    digitalWrite(LED_A, LOW);
    digitalWrite(LED_B, LOW);
  } else {
    auto driveLed = [&](bool arm_sw, bool btn, bool statusOn, uint8_t pin){
      if(!arm_sw){
        digitalWrite(pin, LOW);
        return;
      }
      if(btn || statusOn){
        digitalWrite(pin, blink ? HIGH : LOW);
      } else {
        digitalWrite(pin, HIGH);
      }
    };
    driveLed(armA_sw, startA_btn && !m_fireTimeoutA, onA, LED_A);
    driveLed(armB_sw, startB_btn && !m_fireTimeoutB, onB, LED_B);
  }

  // Periodic TX to Power (state + occasional poll)
  if(now - lastTxMs >= TX_PERIOD_MS){
    lastTxMs = now;
    bool doPoll = (now - lastPollMs >= POLL_PERIOD_MS);
    if(doPoll) lastPollMs = now;
    sendMasterFrame(doPoll, armA_sw, startA_ok, armB_sw, startB_ok);
  }

  // UI
  if (hasDisplay){
    drawUI_BufferOnly();
    flushOled_Guarded();
  }
}
