# ESP32 Self-Balancing Robot

Open-source firmware for a two-wheel self-balancing companion robot built on ESP32-WROOM-32.

## Hardware
- ESP32-WROOM-32 (38-pin, CP2102)
- MPU6050 IMU (vertical mount)
- TB6612FNG motor driver
- 2x JGB37-520 geared motors with encoders (12V, 1:30)
- HC-SR04-P ultrasonic sensor (wide-voltage version, 3.3V)
- 3S 11.1V LiPo battery, LM2596 buck converter set to 5.0V

## Firmware
- 200Hz cascaded PID: vertical loop + velocity loop + turn loop
- Encoder-based velocity feedback, stall protection, fall detection (28° latch)
- Serial tuning commands: `m <angle>` sets mechanical median, `r` clears fall/stall lock
- Telemetry: angle, gyro, encoder counts, PWM, battery, ultrasonic distance
- Wi-Fi/UDP command channel for a phone-based vision brain (person following)

## Wiring notes
- Motor power leads on JGB37-520 are red (-) and white (+); black is encoder GND, blue encoder 3.3V, green/yellow encoder A/B
- TB6612 VM needs 470-1000uF electrolytic + 100nF ceramic in parallel to GND
- Battery ADC divider must be 47k + 10k (never 1k + 2k)

## License
MIT
