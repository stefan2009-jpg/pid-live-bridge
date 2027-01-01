\# pid-live-bridge



Lightweight NDJSON serial telemetry and live PID tuning bridge for ESP32 / STM32 and Python.

Includes a built-in DC motor simulator (`--mock`) with derivative-on-measurement filtering so you can test step responses without hardware.



!\[PID Live Bridge demo](demo.png)



\## Quick start



```bash

pip install -e .

pid-bridge --mock

```



With hardware connected over USB serial:



```bash

pid-bridge --port COM3 --baud 115200

```



\## Serial protocol (NDJSON)



\- Telemetry (`MCU -> PC`): `{"t":1240,"sp":180.0,"pv":176.4,"out":0.61,"kp":0.015,"ki":0.045,"kd":0.0004}`

\- Update gains (`PC -> MCU`): `{"cmd":"pid","kp":0.02,"ki":0.05,"kd":0.0005}`

\- Step command (`PC -> MCU`): `{"cmd":"step","sp":180.0}`

\- Emergency stop (`PC -> MCU`): `{"cmd":"stop"}`



