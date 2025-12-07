# 🚀 Launch Controller Binary Protocol — Full Engineering Specification
Version: 1.0  
Status: Stable (matches current firmware)  
Author: Konstantin Pochkaev  

---

# 1. Overview

This document defines the **binary RS‑485 communication protocol** used between:

- **Master (Remote) Module**  
- **Power (Ignition) Module**

The protocol is designed for **high‑reliability ignition systems**, with:

- deterministic timing  
- compact frames (6 bytes → Master, 9 bytes → Power)  
- CRC‑8 protection  
- sequence counters  
- hardware sync bytes  
- explicit ARM/START bits  
- igniter status reporting  

It is engineered for **SoftwareSerial @ 9600 baud**, ensuring compatibility with noisy or low‑cost transceivers.

---

# 2. Physical Layer

**Transport:** RS‑485 half‑duplex  
**Baud rate:** 9600  
**Frame format:** 8N1  
**Direction control:** Master and Power assert DE/RE high only during TX  
**Line idle state:** HIGH (mark)

**Timing constraints:**
- Minimum idle time between frames: **3 character times** (≈ 3.1 ms)  
- Master sends continuous state frames every **50 ms**  
- Full status polls every **300 ms**  

---

# 3. Master-to-Power Frame (6 bytes)

### 3.1 Frame diagram

```
Byte:   0    1    2     3     4     5
       ┌────┬────┬─────┬─────┬─────┬─────┐
       │0xAA│0x55│Type │ Seq │Bits │ CRC │
       └────┴────┴─────┴─────┴─────┴─────┘
```

### 3.2 Description

| Byte | Name | Description |
|------|------|-------------|
| 0 | `0xAA` | Header sync 1 |
| 1 | `0x55` | Header sync 2 |
| 2 | `Type` | 0x01 = STATE, 0x02 = STATE+POLL |
| 3 | `Seq` | Monotonic sequence (0–255, wraps) |
| 4 | `Bits` | Packed control bits |
| 5 | `CRC` | CRC‑8 Dallas/Maxim of bytes 2–4 |

### 3.3 Type Field

- **0x01 — STATE**
  - Master → sends control only
  - No reply from Power

- **0x02 — STATE+POLL**
  - Power must reply with status frame within **3–10 ms**

### 3.4 Bits Field (Master → Power)

```
bit0 = ARM_A
bit1 = START_A
bit2 = ARM_B
bit3 = START_B
bit4–7 = reserved (must be 0)
```

Binary example:

```
0b00001011
       │││└── START_A=1
       ││└─── ARM_A=1
       │└──── START_B=0
       └───── ARM_B=1
```

---

# 4. Power-to-Master Frame (9 bytes)

Sent **only** as reply to `Type=0x02` (poll).

### 4.1 Frame diagram

```
Byte:   0    1    2    3     4     5    6    7    8
       ┌────┬────┬────┬─────┬─────┬────┬────┬────┬────┐
       │0x55│0xAA│0x81│SeqEc│Bits │VBx10│IAx10│IBx10│CRC│
       └────┴────┴────┴─────┴─────┴────┴────┴────┴────┘
```

### 4.2 Description

| Byte | Name | Description |
|------|------|-------------|
| 0 | `0x55` | Header sync 1 |
| 1 | `0xAA` | Header sync 2 |
| 2 | `0x81` | Status frame type |
| 3 | `SeqEcho` | Echo of Master's SEQ |
| 4 | `Bits` | Packed status bits |
| 5 | `VBATx10` | Battery voltage ×10 |
| 6 | `IAx10` | Current A ×10 in amps |
| 7 | `IBx10` | Current B ×10 in amps |
| 8 | `CRC` | CRC‑8 Dallas/Maxim of bytes 2–7 |

### 4.3 Bits Field (Power → Master)

```
bit0 = ARM_A_seen  
bit1 = ON_A  
bit2 = ARM_B_seen  
bit3 = ON_B  
bit4 = KEY_OK  
bit5 = PRES_A  
bit6 = PRES_B  
bit7 = FAULT_ANY
```

Example:

```
0b11101011
 ││││││└─ ARM_A_seen=1
 │││││└── ON_A=1
 ││││└─── ARM_B_seen=0
 │││└──── ON_B=1
 ││└───── KEY_OK=0 ((!) no key)
 │└────── PRES_A=1
 └─────── PRES_B=1 (FAULT_ANY=1)
```

---

# 5. CRC‑8 (Dallas/Maxim)

Polynomial:  
```
0x31 (reflected 0x8C)
```

Properties:
- Initial value = 0
- Reflected input and output
- Known as "CRC-8 MAXIM"

### 5.1 C reference

```c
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
```

---

# 6. Timing Requirements

### 6.1 Master TX

Master sends frames:

| Event | Period |
|------|--------|
| State frame | every 50 ms |
| Poll frame | every 300 ms |

Master **never** stops sending unless faulted.

### 6.2 Power RX

Power must:

- accept frames at any time  
- process only valid frames (good header + CRC)  
- respond **only to poll frames**

### 6.3 Power TX (reply)

Reply timing target:

```
Delay: 3–10 ms after poll
```

This allows SoftwareSerial + RS‑485 turnaround.

---

# 7. Safety Flow

### 7.1 ARM logic

Master enforces:

- START only valid if ARM already true
- START ignored if arm was enabled while button is held (must release)
- Both modules implement independent timeouts

### 7.2 Link watchdog

Master considers link **fresh** if:

```
millis - lastStatusMs < 500 ms
```

If stale:

- LEDs go dark  
- START is suppressed

### 7.3 Power-side safety

Power refuses to fire if:

- KEY NOT PRESENT  
- ARM bit not present  
- START=1 but no ARM  
- DIAG mode active  
- 10s timeout reached  

On top of that, the firmware implements:

- **Link watchdog on Power** – if no valid master frame is received within
  a timeout (currently 300 ms), both channels are forced SAFE, presence and
  over‑current state are cleared, and MOSFETs are switched off.  
- **Over‑current / short‑circuit protection** – if measured current on a lane
  exceeds a configurable threshold for several consecutive samples, that lane:
  - is immediately switched OFF  
  - is latched in fault state for a lockout period  
  - sets `FAULT_ANY` in the status bits  
  - reports **peak fault current** in `IAx10` / `IBx10` instead of live current

---

# 8. Example Frames

### 8.1 Master sends START_A while armed

```
AA 55 01 3C 03 C2
```

Meaning:

- AA 55 = header
- 01 = state
- 3C = sequence
- 03 = ARM_A=1, START_A=1
- C2 = CRC

### 8.2 Power reply with A firing, B safe

```
55 AA 81 3C 23 7D 14 00 9F
```

Meaning:

- 23 = ARM_A=1, ON_A=1, KEY_OK=1, PRES_A=1, PRES_B=0
- 7D = 12.5 V (125/10)
- 14 = 2.0 A on channel A
- 00 = 0.0 A on channel B

---

# 9. State Machine Description

### 9.1 Master TX state machine

```
[Start]
   ↓ (every 50ms)
Send STATE
   ↓ (every 300ms)
Send STATE+POLL
   ↓
Wait for reply (non-blocking)
```

### 9.2 Power RX state machine

```
WAIT_55 → WAIT_AA → PAYLOAD[3 bytes] → CRC
```

If CRC OK and Type=0x02 → generate reply.

---

# 10. Error Handling

### 10.1 CRC mismatch

- Discard frame  
- Do not respond  
- Do not change outputs  

### 10.2 Unexpected header byte

- Reset RX state machine  

### 10.3 Late or missing Master frames

Power **does not** enforce link timeout—Master does.

---

# 11. Electrical Considerations

- DE/RE must be LOW except during TX  
- GND must be shared  
- Use twisted-pair cable for A/B lines  
- Termination resistor 120 Ω recommended for long runs  
- Isolated DC/DC recommended for pyrotechnic use  

---

# 12. Future Protocol Extensions

Reserved fields allow:

- Telemetry packets  
- Multi-channel expansion  
- Firmware version reporting  
- Error codes  
- Command acks  

---

# 13. Appendix: Full Example Session

### Master:

```
AA 55 01 00 01 C7   (ARM_A=1)
AA 55 01 01 01 C6
AA 55 01 02 03 C0   (START_A=1)
AA 55 02 03 03 06   (poll)
```

### Power:

```
55 AA 81 03 23 7C 14 00 9E
```

- 23 = ARM_A=1, ON_A=1, KEY_OK=1, PRES_A=1, PRES_B=0
- 7C = 12.4V
- 14 = 2.0A

End.
