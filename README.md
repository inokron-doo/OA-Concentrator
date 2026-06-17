# SFS LoRa Concentrator Node Firmware

Open-source firmware for the **SFS LoRa concentrator node**. It receives encoded
sensor packets from field-deployed sensor nodes over LoRa, validates payload
integrity via CRC, and outputs decoded readings as human-readable ASCII serial
data to the edge device (Raspberry Pi).

Part of the **SmartFeed Feed Monitoring System (SFS)** by **Inokron d.o.o.**,
developed under the OpenAgri EU project (SIP13).

- **Version:** v1.0.0
- **Release date:** 2026-06-17
- **Target:** STM32F051K8T7 (ARM Cortex-M0), bare metal — no RTOS
- **Language:** C (STM32 HAL, C99)
- **Licence:** [GPL-3.0](LICENSE)

## Role in the network

The SFS sensor network uses a LoRa **star topology** — one concentrator per
installation, multiple sensor nodes. The concentrator is **receive-only** on the
LoRa channel and acts as the radio-to-serial bridge to the edge device.

The same PCB runs the [sensor firmware](https://github.com/inokron-doo/OA-Sensor)
in the other role; the role is determined solely by the loaded firmware. PCB
documentation is in the [OA-HWcomponents](https://github.com/inokron-doo/OA-HWcomponents)
repository.

## Build and flash

Requires **STM32CubeIDE** and an **ST-Link V2** programmer.

1. Clone the repository:
   `git clone https://github.com/inokron-doo/OA-Concentrator.git`
2. Import into STM32CubeIDE: *File → Import → Existing Projects into Workspace*.
3. Build the **Release** configuration (Ctrl+B).
4. Flash via ST-Link: *Run → Run*.

No compile-time parameters need changing for the concentrator role.

## Usage

On power-up all three LEDs flash once and a boot message is printed to USART2:

```
INOKRON LoRA concentrator,  SystemCoreClock=48000000 [Hz] MCU ID:XXXXXXXX
```

Connect USART2 TX to the Raspberry Pi via a USB-to-TTL adapter (**9600 baud,
8N1**). Decoded readings are emitted one line per measurement, e.g.:

```
SensorID: 1 DISTANCE=1823 [mm]
```

LED diagnostics: **WRK** toggles at 1 Hz, **COMM** pulses on received byte,
**R_ERROR** turns on after >30 s with no valid packet (auto-reboot at 90 s).

## Licence

GPL-3.0 — see [LICENSE](LICENSE). Derivative works must be released under the
same licence with source code made available. Bundled ST HAL/CMSIS drivers
retain their own licences.


## Contact

Inokron d.o.o. — info@inokron.com

---

*Funded by the European Union under the OpenAgri project (SIP13).*
