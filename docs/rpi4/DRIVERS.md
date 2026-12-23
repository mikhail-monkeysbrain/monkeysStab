# Драйверы и интерфейсы MonkeysStab RPi4

## Камера и optical flow

- Камера OV7251, Linux device `/dev/video0`.
- Конфигурация `config/ov7251_current_mount.yaml`; `MONKEYS_CAMERA=/dev/video0`.
- Основной процесс `monkeysstab_optical_flow`; run data сохраняются в `~/monkeysStab_runs/<run-id>_OPTICAL_FLOW/`.
- `MONKEYS_LOCAL_GUI=0` в текущей конфигурации.

## FC и MAVLink

- FC serial: UART3 `/dev/ttyAMA3`, 460800 baud.
- FC wiring: красный провод — физический pin 7; белый — физический pin 29.
- Router: `tools/mavlink_wifi_router.py`, TCP 5760, UDP 14550.
- Optical-flow runtime использует `tcp://127.0.0.1:5760`.

## Corvon CV50

- `MONKEYS_RANGE_PROTOCOL=corvon`; serial `/dev/ttyAMA4` (UART4).
- UART4 physical pins: pin 24 GPIO8/TXD4 и pin 21 GPIO9/RXD4.
- Runtime передаёт этот device в `monkeysstab_optical_flow`.
- Baud rate не указан в EnvironmentFile; сверять с Corvon reader, не угадывать.

## IRC Tramp через GPIO17

Активный транспорт — software one-wire на GPIO17, физический pin 11. Не использовать старые GPIO12/UART5 backend и SmartAudio как текущую схему.

- `tools/tramp_gpio17_v.cpp` — чтение Tramp `v`.
- `tools/tramp_gpio17_read.py` — read-only adapter.
- `tools/tramp_gpio17_set.cpp` + `tools/tramp_gpio17_write.py` — запись частоты из whitelist.
- `tools/tramp_gpio17_power.cpp` + `tools/tramp_gpio17_power.py` — запись мощности с readback-подтверждением.
- `tools/vtx_web_bridge.py` — интерфейс Web UI к GPIO17 backend.
- Транспорт 9600 baud, 8N1; общий lock `/tmp/monkeysstab_tramp_transaction.lock`.
- Разрешённые уровни: 25, 200, 1600, 5000 mW. При старте нет автоматической записи мощности.

### RC10 — частота

Whitelist находится в `tools/rc10_channels.py`. Порядок фиксирован, не сортировать:

| № | Канал | MHz |
|---:|---|---:|
| 1 | A1 | 3083 |
| 2 | A2 | 3114 |
| 3 | A3 | 3145 |
| 4 | A5 | 3207 |
| 5 | A6 | 3238 |
| 6 | A7 | 3269 |
| 7 | B3 | 3255 |
| 8 | B4 | 3275 |
| 9 | B5 | 3295 |
| 10 | B6 | 3315 |
| 11 | B7 | 3335 |
| 12 | C1 | 3170 |
| 13 | D2 | 3345 |
| 14 | D5 | 3420 |
| 15 | D8 | 3495 |
| 16 | E4 | 3380 |
| 17 | E5 | 3405 |
| 18 | E7 | 3455 |
| 19 | E8 | 3480 |
| 20 | F2 | 3350 |

RC10 переключает частоту независимо от ARM/DISARM. Перед транзакцией обязательна свежая телеметрия FC; ручная смена частоты через Web UI остаётся доступна только при DISARMED.

### RC11 — мощность

RC11 независим от ARM/DISARM. Текущая конфигурация:

| PWM | Мощность |
|---:|---:|
| 1000–1119 | 25 mW |
| 1120–1399 | 200 mW |
| 1400–1611 | 1600 mW |
| 1612–1861 | 5000 mW |
| 1862–2000 | 5000 mW |

- Уровни `(25, 200, 1600, 5000, 5000)`; границы `(1120, 1400, 1612, 1862)`.
- Гистерезис ±20 PWM; стабилизация 50 ms; telemetry max age 0.5 s.
- При старте начальная зона запоминается без команды VTX.
- Ошибка команды не вызывает повторы до перехода в другую зону.
- Две верхние позиции намеренно соответствуют 5000 mW.

## JTVTX OSD sender

- `tools/jtzero_vtx_osd_sender.py` отправляет MAVLink DATA96 через `tcp:127.0.0.1:5760` с периодом 0.5 s.
- Использует только подтверждённое состояние `/tmp/jtzero_vtx_state.json` и whitelist RC10.
- Если state-файл отсутствует после reboot, выполняется read-only Tramp read для восстановления состояния; power write при старте не выполняется.

## Общие правила

- Не запускать два Tramp клиента одновременно; использовать общий transaction lock.
- Не открывать UART3/UART4 из сторонних процессов.
- Сохранять readback-подтверждение записи частоты/мощности.
- Не возвращать GPIO12/UART5 legacy backend без отдельного решения.
