# WALL-E Wiring Guide

| H-bridge pin | Arduino UNO pin<br> |
| ------------ | ------------------- |
| In-1         | 5~                  |
| In-2         | 6~                  |
| In-3         | 3~                  |
| In-4         | 11~                 |
| ENA          | Tied to 5V          |
| ENB          | Tied to 5V          |
| +12V         | V-in                |
| GND          | GND                 |

| H-bridge pin | Motor | wire color |
| ------------ | ----- | ---------- |
| Out-1        | Right | Red        |
| Out-2        | Right | Black      |
| Out-3        | Left  | Red        |
| Out-4        | Left  | Black      |

Some wires will likely have to be swapped after testing for forward direction on both motors.

| Servo pin color   | Arduino UNO pin |
| ----------------- | --------------- |
| Brown (GND)       | GND             |
| Red (Vcc)         | 5V              |
| Orange (PWM Sig)  | 9~              |

| Ultrasonic Sensor pin | Color  | Arduino UNO pin       |
| --------------------- | ------ | --------------------- |
| Trig                  | Green  | 8                     |
| Echo                  | Purple | 2                     |
| Vcc                   | Blue   | IOREF                 |
| GND                   | Black  | GND                   |
