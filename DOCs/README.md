# 🚀 Launch Controller System

Dual‑channel high‑safety **launch / ignition controller** based on two Arduino Nano modules:

- **Master (Remote) Module** – user interface, ARM/START controls, safety logic, OLED UI  
- **Power (Ignition) Module** – MOSFET drivers, current measurement, igniter presence detection, key lock, diagnostics  

Modules communicate over **RS‑485** using a compact **binary protocol** with CRC and multiple safety layers.

This repository contains **hardware, firmware and protocol documentation** for the complete system.

---

## ✨ Features

- ✅ **Two completely independent channels**: A and B  
- ✅ **Master / Power split architecture** for safety  
- ✅ **RS‑485 binary protocol @ 9600 baud** with CRC‑8 Dallas/Maxim  
- ✅ **ARM switches + START buttons** with strict logic (no “arm while holding fire” accidents)  
- ✅ **Key lock** on power module (no key → system locked)  
- ✅ **10 s hard cutoff** on **both** Master and Power modules  
- ✅ **Igniter presence detection** using resistance‑based sensing on dedicated sense pins  
- ✅ **Current measurement** (ACS712) per channel  
- ✅ **OLED UI** on both modules (Master: 128×64, Power: 128×32)  
- ✅ **Diagnostic mode** on Power: quickly shows if igniters are connected without talking to Master  
- ✅ **Watchdog & link monitoring**: stale link = no ignition  

Designed for **pyrotechnic igniters, rocket launchers, squibs** or similar devices where safety is critical.

---

## 🧱 Repository Layout

Current layout in this repository:

```text
.
├── arduino_remote_module/
│   └── arduino_remote_module.ino    # Master (remote) firmware
├── arduino_power_module/
│   └── arduino_power_module.ino     # Power (ignition) firmware
├── DOCs/
│   ├── README.md                    # System overview (this file)
│   └── protocol.md                  # Full protocol specification
└── 3d parts/                        # Enclosure / case models
```

---

## 🧩 System Architecture

### High‑level block diagram

```text
        ┌──────────────────────┐                 ┌──────────────────────┐
        │      MASTER          │     RS‑485      │        POWER         │
        │  (Remote / UI)       │◀──────────────▶│   (Ignition Unit)    │
        └──────────────────────┘                 └──────────────────────┘
                 │ ARM/START buttons                       │
                 │ ARM LEDs                                │
                 │ Handheld battery sense                  │
                 │ OLED UI                                 │
                                                         ┌─┴────────────┐
                                                         │ MOSFET A/B   │
                                                         │ relay coils  │
                                                         │ 30A relays   │
                                                         │ Igniters (+) │
                                                         │ VBAT sense   │
                                                         │ ACS712       │
                                                         │ Presence A/B │
                                                         │ Key switch   │
                                                         │ OLED UI      │
                                                         └──────────────┘
```

- **Master** never drives igniters directly; it only sends ARM/START state to the Power module.
- **Power** is the only unit that can energize igniters and enforces its own safety rules.

---

## 🔌 Hardware Overview

### Master Module (Remote)

- **MCU**: Arduino Nano (ATmega328P, 5 V)
- **Display**: 0.96″ OLED SSD1306, 128×64, I²C
- **Comm**: MAX485 (or similar RS‑485 transceiver)
- **Inputs**:
  - `D4` – ARM_A switch (active‑low)
  - `D5` – ARM_B switch (active‑low)
  - `D7` – START_A button (BTN_A, active‑low)
  - `D9` – START_B button (BTN_B, active‑low)
- **Outputs**:
  - `D6` – LED_A (channel A indicator)
  - `D8` – LED_B (channel B indicator)
- **Battery sense**:
  - `A0` – handheld battery via 100k/100k divider
  - Internal 1.1 V reference used to compute actual Vcc for accurate ADC scaling
- **RS‑485**:
  - `D2` – DE/RE (direction control)
  - `D10` – RO → SoftwareSerial RX
  - `D11` – DI → SoftwareSerial TX

### Power Module (Ignition)

- **MCU**: Arduino Nano (ATmega328P, 5 V)
- **Display**: 0.91/0.96″ OLED SSD1306, 128×32, I²C
- **Comm**: MAX485 / RS‑485 transceiver
- **Outputs**:
  - `D3` – MOSFET A gate
  - `D5` – MOSFET B gate
- **Inputs / Sensors**:
  - `A3` – ACS712 channel A analog output
  - `A7` – ACS712 channel B analog output
  - `A0` – VBAT sense via 10k/4.7k divider from ignition battery
  - `A1` – presence sense lane A (divider: 10k + 4.7k)
  - `A2` – presence sense lane B (divider: 10k + 4.7k)
- **Status LEDs**:
  - `D9`  – lane A status
  - `D12` – lane B status
- **Safety inputs**:
  - `D4` – KEY switch (active‑low). No key = system locked.
  - `D8` – DIAG button (active‑low). While held → enters diagnostic mode.

### Ignition path and relay topology

The current hardware **does not connect igniters directly through the MOSFETs**.
Instead, each lane uses an automotive **30 A relay** in the high‑side path:

```text
Ignition battery + ── fuse ── relay contact ── igniter + 
igniter – ──────────────────────────────── battery –

Relay coil + ─────────────── ignition battery +
Relay coil – ── MOSFET (D3/D5) ── battery –
```

- The MOSFETs on `D3` / `D5` low‑side the relay coils.  
- The relay contacts switch battery **+** to the igniters; igniter **–** is
  tied directly to battery **–**.  
- Over‑current measurement (ACS712) and presence sensing are still performed
  on the Power side; only the high‑current switching element changed from
  “MOSFET directly to igniter” to “MOSFET‑driven relay”.

---

## 🔒 Safety Model

The system intentionally has **multiple layers of safety**, implemented in hardware and firmware:

1. **Hardware ARM switches** on Master – operator must intentionally arm each lane.
2. **Key switch** on Power – without key, Power refuses to energize igniters.
3. **Master START logic**:
   - START is only valid if **ARM is already active**.
   - If operator is holding START and then ARM is switched on, that cycle is blocked (must release and press again).
4. **Link watchdog**:
   - Master watches for Power’s status frames.
   - If no valid frame for **> 500 ms**, link is considered stale → ignitions locked, LEDs off, START suppressed.
   - Power has its own link timeout (≈300 ms) and will force both lanes SAFE if Master stops sending valid frames.
5. **Master 10s timeout**:
   - If START is held for >10 seconds, Master stops sending START=true until button is released.
6. **Power 10s timeout**:
   - If MOSFET has been ON for >10 seconds, Power forcibly turns it OFF and blocks it until Master’s START goes low again.
7. **Diagnostic mode**:
   - When DIAG button is held, Power ignores RS‑485 data and never fires.
8. **Over‑current / short‑circuit protection** on Power:
   - If measured current on a lane exceeds a configured threshold for several consecutive samples, that lane is turned off, latched in FAULT state for a lockout period, and `FAULT_ANY` is reported to the Master together with the **peak fault current**.
9. **Watchdog timers (AVR WDT)** on both MCUs:
   - Unexpected lockup will reset the microcontroller.

---

## 🛰️ Communication Protocol (Summary)

The link is **binary, packet‑based, little‑endian**, with hardware headers and CRC‑8.

### Master → Power (6 bytes)

```text
AA 55  TT  SEQ  BITS  CRC
```

- `AA 55` – sync/header
- `TT` – type:
  - `0x01` – **STATE** (control only)
  - `0x02` – **STATE+POLL** (control + request status)
- `SEQ` – sequence counter (0–255, wraps)
- `BITS` – ARM/START bits from Master:
  - `bit0` – ARM_A
  - `bit1` – START_A
  - `bit2` – ARM_B
  - `bit3` – START_B
- `CRC` – CRC‑8 Dallas/Maxim over bytes `[TT, SEQ, BITS]`

### Power → Master (9 bytes, reply to POLL only)

```text
55 AA  81  SEQ  BITS  VB  IA  IB  CRC
```

- `55 AA` – sync/header
- `81` – status frame type
- `SEQ` – echo of Master’s SEQ
- `BITS` – status bits:
  - `bit0` – ARM_A_seen  (Power’s internal view)
  - `bit1` – ON_A        (MOSFET A actually on)
  - `bit2` – ARM_B_seen
  - `bit3` – ON_B
  - `bit4` – KEY_OK      (key present)
  - `bit5` – PRES_A      (bulb present lane A)
  - `bit6` – PRES_B      (bulb present lane B)
- `VB` – `VBATx10` → battery voltage = `VB / 10.0`
- `IA` – `IAx10` → current A = `IA / 10.0`
- `IB` – `IBx10` → current B = `IB / 10.0`
- `CRC` – CRC‑8 Dallas/Maxim over bytes `[0x81, SEQ, BITS, VB, IA, IB]`

For a **full protocol breakdown** with example frames and timing diagrams, see `DOCs/protocol.md`.

---

## 📺 Master OLED UI

Master display is 128×64 with 4 text lines:

Example layout:

```text
Ign:12.5V  Bat:3.8V *
A:ARM  [ON]  I:2.3(OK)
B:SAFE [  ]  I:0.0(--)
Age:0456 RX:03  04:19
```

- **Top line:**
  - `Ign:` – ignition battery voltage from Power (`VBATx10`)
  - `Bat:` – local remote battery voltage (from A0 with calibrated Vcc)
  - `*` – link fresh (recent valid frame)
- **A/B lines:**
  - `ARM` / `SAFE` / `LOCK`
    - `LOCK` if `KEY_OK == 0`
  - `[ON]` when MOSFET is actually on (from `ON_A`/`ON_B`)
  - `I:X.X` current from `IAx10` / `IBx10`
  - `(OK)` or `(-- )` from `PRES_A` / `PRES_B` (presence sensing)
- **Bottom line:**
  - `Age:####` – Age in ms of last good status (fixed width 4 digits)
  - `RX:##` – Received status frames per second (0–99)
  - `mm:ss` – Uptime of Master in minutes:seconds

---

## 📺 Power OLED UI

Power display is 128×32 with 3 text lines, e.g.:

```text
VBat:12.4V link: ok
A ARM [ON] I:2.3A
B SAFE[  ]I:0.0A
```

- Shows battery voltage, link status, lane ARMED/SAFE, ON flag, and simplified current.
- In DIAG mode, it may show a simple `DIAG` screen plus presence.

---

## 🧪 Diagnostic Mode (Power)

Triggered by pressing and holding the **DIAG button** on Power.

Flow:

1. **Enter DIAG**:
   - Stop processing RS‑485 frames.
   - Switch both MOSFETs OFF.
   - Turn lane LEDs OFF.
2. **Blackout period**:
   - Keep LEDs off for **1.5 seconds** to let everything discharge.
3. **Presence measurement**:
   - For lane A and B, measure analog ratio at SENSE_A/SENSE_B (A1/A2).
   - Use 10k + 4.7k divider tied into the VBAT / relay test network.
   - With the current **relay + Rtest** topology:
     - igniter present ⇒ ratio `Vsense/Vbat` is very small (near 0)  
     - igniter open   ⇒ ratio is significantly larger
4. **Blink sequence**:
   - Blink both LEDs together **3 times** at a slower blink rate (~320 ms).
5. **Result display**:
   - LED A ON if igniter present on lane A.
   - LED B ON if igniter present on lane B.
   - Indication persists as long as DIAG button is held.
6. **Exit DIAG**:
   - On button release, LEDs are cleared; normal RS‑485 operation resumes.

This mode is ideal for **field checks** without needing the Master online.

---

## 🧮 Presence Detection Details

Presence is measured at the **igniter “+” connector** using a small test
network, so only a tiny current flows when the system is armed but not firing.

One lane around the igniter “+” looks like this:

```text
                 (to relay pin 87) 
                       + -------------> Igniter + 
                       |
                       |
                    R2 10k
                       |
                       +--------> SENSE_A/SENSE_B (A1/A2)
                       |
            R1 10k     |      
  Arduino 5V ----/\/\/-+      
                       |      
                    R3 4.7k   
                       |      
  Arduino GND ---------------------------> Igniter – / system ground
```

- `R1` and `R3` form a bias network from 5 V to GND; without anything else,
  they hold the sense node at a mid‑level voltage.  
- `R2` connects the igniter “+” node (through the relay contact) into this
  bias network, so the presence of an igniter changes the sense voltage.  

Firmware normalizes the sense voltage against the ignition battery and works
with the dimensionless ratio:

```text
ratio = Vsense / Vbat
```

With the current firmware:

- `PRES_ASSERT_MAX = 0.03`  → presence asserted if `ratio ≤ 3%`  
- `PRES_CLEAR_MIN  = 0.08`  → presence cleared if `ratio ≥ 8%`  

with a small debounce counter over multiple samples to avoid flicker in noisy
conditions. Below ≈3 % the lane is considered **PRESENT**, above ≈8 % it is
considered **OPEN**.

---

## 📈 Current Measurement Details

- Sensor: **ACS712** (common Hall‑effect current sensor)
- Output is ~Vcc/2 at 0 A; we:
  - Auto‑zero at boot.
  - Track slow drift when not firing.
- ADC → amps:
  1. Convert ADC reading to voltage difference from zero point.
  2. Divide by ACS sensitivity (e.g., 0.185 V/A).
  3. Clamp negative values to 0.
  4. Apply small deadband (±0.05 A).
- Currents are only **reported** when lane is ARMED; otherwise shown as 0 A.

---

## 🛠️ Building & Flashing

1. Open `arduino_remote_module/arduino_remote_module.ino` in Arduino IDE (or PlatformIO).
2. Select **Arduino Nano** and appropriate bootloader (Old Bootloader for many clones).
3. Set baud rate / board parameters as usual.
4. Flash the Master firmware.
5. Open `arduino_power_module/arduino_power_module.ino`.
6. Flash the Power firmware.
7. Connect RS‑485 lines and power supplies.
8. Verify serial speeds and DE/RE pin mapping if using a different Nano.

---

## 🧪 Basic Test Procedure

1. **Power only Power module**, check OLED and LEDs.
2. Turn **key ON**.
3. Enter **DIAG**, verify presence detection with and without igniters.
4. Connect **Master**, bring up RS‑485.
5. Flip ARM_A and observe:
   - Master shows A:ARM.
   - Power shows ARM A.
6. Press START_A briefly:
   - LEDs blink and MOSFET activates.
   - Current appears on both Master and Power.
7. Hold START_A >10 s:
   - Both Master and Power time‑outs should stop the output.

Repeat for channel B.

---

## 🐞 Troubleshooting Guide

- **No status on Master (Age increases, RX=0)**  
  - Check RS‑485 wiring and transceiver orientation.  
  - Confirm shared GND.  
  - Verify Power is actually replying to POLL frames.

- **LOCK shown instead of ARM/SAFE**  
  - Key not present on Power (`KEY_OK = 0`).  
  - Check the key switch wiring on D4 (Power).

- **Presence always `OK` even with no bulb**  
  - Verify 10k/4.7k divider wiring on A6/A7.  
  - Measure Vsense with a multimeter.

- **Current readings seem random when SAFE**  
  - In current firmware, current is only reported when ARMED; if you changed logic, ensure the zero‑offset handling is intact.

---

## 📄 Related Docs

- `DOCs/protocol.md` – Full binary protocol guide with worked examples  
- `DOCs/README.md` – This system‑level overview and hardware notes

---

## 📜 License

Choose your preferred license (MIT, GPL, proprietary, etc.) and replace this section.  
Example:

```text
MIT License

Copyright (c) ...
...
```

---

## 👤 Author

**Konstantin Pochkaev**  
Custom launch controller firmware & hardware design.

Contributions, forks, and extensions (extra channels, telemetry logging, etc.) are welcome.  
If you build or fly with this system, photos and notes are highly appreciated! 🚀
