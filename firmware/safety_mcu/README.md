# Safety microcontroller firmware

Status: **planned** (T-106, Phase 1-2). Bridge on the Jetson: `src/asv_drivers/safety_mcu_bridge`.

## Job

A small microcontroller next to the power distribution that:

1. **Reads** the hardware e-stop chain (physical buttons, wireless e-stop receiver) and whether
   thruster power is present. It does **not** implement the e-stop: the chain cuts thruster
   power in hardware and works with the Jetson and the MCU both off.
2. Measures battery voltage and current.
3. Drives the mode/status light from the supervisor's mode (colours and patterns per the final
   2027 handbook, Q-002), and shows "no Jetson heartbeat" by itself if the Jetson goes silent.
4. Reports all of it to the Jetson over a framed serial link (USB-serial or UART).

## Protocol (to be fixed when implemented)

- Frames: `0xA5 | len | type | payload | CRC-16/CCITT`, little-endian; the receiver resyncs
  one byte at a time (same approach as the VN-200 and UM982 framers).
- MCU -> Jetson at 20 Hz: e-stop bits, thruster power, battery V/I, uptime, firmware version.
- Jetson -> MCU at 10 Hz: heartbeat counter + mode for the light.

## Open

- MCU choice (anything with a hardware UART, ADCs and a watchdog; an RP2040 or STM32 board is
  enough) and wiring: decide with the electrical design.
- Whether the light is driven by the MCU or by the Pixhawk (ArduPilot can drive LEDs).
