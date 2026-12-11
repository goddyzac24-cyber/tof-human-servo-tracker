# VL53L5CX 10 Hz STM32 firmware

This is an isolated working copy of the original STM32L476 project. It keeps the
8-by-8, four-target VL53L5CX data and sends a compact CRC32-protected binary frame.

- Sensor rate: 10 Hz
- Integration: 15 ms (four integrations per 8-by-8 frame)
- MCU clock: 32 MHz MSI
- I2C: Fast-mode Plus, approximately 1 MHz
- UART: 1,000,000 baud, interrupt-driven
- Wire frame: `TOF4_BINARY_V1`, 2,896 bytes including CRC32

The connected-board measurement on 2026-09-30 was 10.11 Hz on the ROS 2
`/tof/frame` topic. The final binary and checksum are stored in `../prebuilt/`.

Back up the MCU flash before replacing firmware on a new board.
