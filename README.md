# Anti-decubitus Mattress Controller — Early Prototype (v0.1.0)

自适应防压疮床垫控制程序的早期原型，仅用于个人技术作品展示与代码审阅。

## Snapshot scope / 版本说明

This repository contains the three original source files from the `v0.1.0` snapshot. It does not include later firmware, private development history, schematics, or clinical validation data.

本仓库是独立公开展示版本，并非后续 v1.0.0 六路控制程序。早期原型代码与后续实现存在实质性区别。

## Architecture / 技术设计

- ESP32-S3 with Arduino-style C++ firmware.
- Eight pressure-sensing channels through an I²C multiplexer.
- Firmware state machine for manually selected fill, vent and hold modes.
- Threshold-based valve control, measurement filtering, serial status reporting, and prototype fault-handling logic.
- The early source uses a 1,000 ms sampling interval; later firmware differs.

## Source files

| File | Purpose |
| --- | --- |
| `main.ino` | Main controller, mode logic, pressure feedback and serial status reporting |
| `AGR12_Array.h` | Pressure sensor array interface |
| `AAG12_Array.cpp` | Sensor array implementation and I²C channel access |

## Limitations

Historical engineering prototype only. Not a certified medical device; not for use on people or in clinical care. Hardware performance and safe operation have not been established by this public snapshot. The code does not control the external pump automatically. Publication is for inspection of the early implementation, not a claim of clinical effectiveness or deployment readiness.
