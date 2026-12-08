# Quectel EC600N 4G LTE Firmware Library for STM32F4

Production-grade C driver for **Quectel EC600N** (Cat 1 LTE) communicating over **USART1 with 2-way DMA** and automated state machine manager, re-architected strictly in accordance with [`TESTED_EC600N_DEBUG.md`](../../TESTED_EC600N_DEBUG.md).

---

## 1. Modular Architecture (Section 12)

The driver is partitioned into modular, single-responsibility components:

```
Drivers/EC600N/
├── Inc/
│   ├── ec600n.h        # Public APIs (EC600N_Init, EC600N_Process, EC600N_Publish, etc.) & state machine
│   ├── ec600n_mqtt.h   # Hardware MQTT client with TLS 1.2 & asynchronous URC synchronization
│   ├── ec600n_parser.h # AT line assembly, prompt '>' detector, & URC dispatcher table
│   ├── ec600n_uart.h   # USART1 2-way DMA (circular RX + IDLE, ring buffer, fault auto-recovery)
│   ├── ec600n_config.h # System parameters (APN, broker credentials, TLS, timeouts, buffer sizes)
│   └── ec600n_at.h     # Backward-compatibility interface for legacy applications
└── Src/
    ├── ec600n.c        # High-level 16-step boot sequence, auto-reconnect engine, and queries
    ├── ec600n_mqtt.c   # QMTCFG, QSSLCFG, QMTOPEN, QMTCONN, QMTPUBEX, QMTSUB routines
    ├── ec600n_parser.c # Line tokenization, prompt detection, URC routing, and synchronous cmd engine
    ├── ec600n_uart.c   # Low-level DMA ISR callbacks, circular FIFO ring buffer, error flags clearing
    └── ec600n_at.c     # Legacy wrapper implementations
```

---

## 2. Boot Sequence State Machine (Section 11)

The firmware automates the verified 16-step initialization procedure non-blockingly:

```mermaid
flowchart TD
    S0["1. Boot Wait (3000 ms)"] --> S1["2. AT Handshake (AT -> OK)"]
    S1 --> S2["ATE0 (Echo Off) & CMEE=2"]
    S2 --> S3["Read Info (ATI, GSN, CIMI, QCCID)"]
    S3 --> S4["3. Check SIM (AT+CPIN? -> READY)"]
    S4 --> S5["4. Check Signal (AT+CSQ)"]
    S5 --> S6["5. Network Registration (AT+CEREG?)"]
    S6 --> S7["6. Attach Status (AT+CGATT? -> 1)"]
    S7 --> S8["7. Configure APN (m-wap, auth 0)"]
    S8 --> S9["8. Activate PDP (AT+QIACT=1)"]
    S9 --> S10["9. Verify IP (AT+QIACT? / CGPADDR)"]
    S10 --> S11["10. Configure TLS 1.2 (AT+QSSLCFG)"]
    S11 --> S12["11. Configure MQTT (AT+QMTCFG)"]
    S12 --> S13["12. Open Broker (AT+QMTOPEN -> +QMTOPEN: 1,0)"]
    S13 --> S14["13. Login Client (AT+QMTCONN -> +QMTCONN: 1,0,0)"]
    S14 --> S15["14. Subscribe Topics (AT+QMTSUB -> +QMTSUB: 1,1,0,0)"]
    S15 --> S16["15. Publish Test (AT+QMTPUBEX -> +QMTPUBEX: 1,0,0)"]
    S16 --> S17["16. READY State (Normal App Traffic)"]
```

---

## 3. Verified System & Network Parameters

| Parameter | Configuration | AT Command Tested |
|---|---|---|
| **Cellular SIM** | MobiFone | `AT+CPIN?` -> `+CPIN: READY` |
| **APN** | `m-wap` (Auth: None) | `AT+QICSGP=1,1,"m-wap","","",0` |
| **PDP Context** | Context 1 Active | `AT+QIACT=1` -> verify IP via `AT+QIACT?` |
| **TLS Version** | TLS 1.2 | `AT+QSSLCFG="sslversion",1,4` |
| **Server Name Indication** | Enabled | `AT+QSSLCFG="sni",1,1` |
| **SSL Security Level** | 0 (No CA verification for test) | `AT+QSSLCFG="seclevel",1,0` |
| **MQTT Client Index** | 1 (SSL Context 1) | `AT+QMTCFG="ssl",1,1,1` |
| **MQTT Version** | 3.1.1 (Value: 4) | `AT+QMTCFG="version",1,4` |
| **MQTT Keep Alive** | 60 seconds | `AT+QMTCFG="keepalive",1,60` |
| **MQTT Broker** | `m12dfadd.ala.asia-southeast1.emqxsl.com` | Port `8883` |
| **MQTT Client ID** | `EC600N_TEST_1` | `AT+QMTCONN=1,"EC600N_TEST_1","STM32F4","1"` |
| **Publish Topic** | `device/test` | `AT+QMTPUBEX=1,0,0,0,"device/test",18` |
| **Subscribe Topic** | `device/command` | `AT+QMTSUB=1,1,"device/command",0` |

---

## 4. Fault-Tolerant Reconnect Engine (Section 15)

When an MQTT link drop is signaled by URC `+QMTSTAT: 1,<err>` or a network timeout occurs:
1. **Exponential Backoff:** Retries are staged progressively at **2s -> 5s -> 10s -> 30s -> 60s** (subsequent attempts held at 60s).
2. **Context Preservation:** Does **not** abruptly reset hardware pins.
3. **Step-by-step Recovery:**
   - Checks if LTE network is registered (`AT+CEREG?`). If lost, waits for network attach.
   - Checks if PDP context is active (`AT+QIACT?`). If deactivated, executes `AT+QIACT=1`.
   - If PDP is already active, jumps directly to broker re-opening (`AT+QMTOPEN=1,...`) and re-login (`AT+QMTCONN=1,...`).
4. **Auto-Resubscribe:** Automatically re-subscribes all application-registered topics upon reconnection.

---

## 5. C API Reference (Section 12)

```c
#include "ec600n.h"

/* 1. Initialize EC600N driver and start boot state machine */
void EC600N_Init(void);

/* 2. Run inside while(1) to process DMA ring buffer, URCs, and state machine */
void EC600N_Process(void);

/* 3. Query readiness */
bool EC600N_IsReady(void);
bool EC600N_IsMQTTConnected(void);

/* 4. Publish message (Wait for '>' prompt, send payload, wait for +QMTPUBEX URC) */
bool EC600N_Publish(const char *topic, const uint8_t *payload, uint16_t length);

/* 5. Register topic to subscribe (Cached and automatically resubscribed on reconnect) */
bool EC600N_Subscribe(const char *topic, uint8_t qos);

/* 6. Force reconnection sequence */
void EC600N_Reconnect(void);

/* 7. Register incoming MQTT message handler */
void EC600N_SetMQTTRecvCallback(ec600n_mqtt_recv_cb_t cb);

/* 8. Diagnostic Getters */
const char*    EC600N_GetIP(void);
int16_t        EC600N_GetRssiDbm(void);
uint8_t        EC600N_GetSignalBars(void);
ec600n_state_t EC600N_GetState(void);
```

---

## 6. Hardware Wiring (STM32F401 <-> EC600N)

- **USART1_TX (PA9)**  --> **EC600N RXD** (3.3V CMOS compatible)
- **USART1_RX (PA10)** <-- **EC600N TXD** (3.3V CMOS compatible)
- **GND**              <--> **GND** (Common reference ground)
- **VBAT (3.8V - 4.2V, 2A peak)** --> External power supply (Do NOT power directly from STM32 3.3V pin!)
