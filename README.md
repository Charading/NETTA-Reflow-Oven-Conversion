# NETTA Reflow Oven

A DIY reflow oven controller based on the ESP32.

## Project Structure

```
NETTA_Reflow_Oven/
├── firmware/       # ESP32 PlatformIO project
├── hardware/       # PCB designs, schematics, 3D models
└── docs/           # Documentation
```

## Features

- **Temperature Control**: PID-controlled SSR for precise heating
- **Multiple Profiles**: 600s, 400s, and 30s test profiles
- **TFT Display**: Real-time temperature and profile graph
- **Servo Door Control**: Automatic door opening during cooling
- **WiFi OTA Updates**: Update firmware wirelessly
- **Safety Features**: Auto-stop, cooling phase door control

## WiFi OTA Update

1. Connect to WiFi: `ReflowOven` (password: `reflow1234`)
2. Open browser: `http://192.168.4.1`
3. Upload new `firmware.bin` file

## Button Controls

| Button | Stopped | Running |
|--------|---------|---------|
| Test (GP27) | Cycle profile / Hold 3s: WiFi info | Stop reflow |
| Start (GP17) | Start reflow | Pause / Hold 2s: Stop |
| Page (GP32) | Switch page | Switch page |
| Pause (GP35) | Toggle door | Pause/Resume |

## Building Firmware

Requires [PlatformIO](https://platformio.org/).

```bash
cd firmware
pio run -t upload
```

## License

MIT
