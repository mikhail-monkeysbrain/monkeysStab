# Архитектура и запуск MonkeysStab на Raspberry Pi 4

## Платформа

- Raspberry Pi 4 Model B Rev 1.5 (BCM2711), Debian 13 Trixie, aarch64.
- Kernel `6.18.65+rpt-rpi-v8`.
- OV7251 `/dev/video0`; FC UART3 `/dev/ttyAMA3`; Corvon CV50 UART4 `/dev/ttyAMA4`; VTX IRC Tramp GPIO17 / physical pin 11.

## Потоки данных

```text
FC ── UART3 / ttyAMA3 ──> mavlink_wifi_router
                              ├── TCP 127.0.0.1:5760 ──> optical-flow runtime
                              │                         └── MAVLink to FC
                              └── UDP :14550 ──> GCS

OV7251 /dev/video0 ────────────────┐
                                   ├──> monkeysstab_optical_flow
CV50 /dev/ttyAMA4 (UART4) ─────────┘

RC telemetry ──> Web service ──> RC10 / RC11 workers ──> vtx_web_bridge
                                                           │
                                                    Tramp lock
                                                           │
                                                    GPIO17 / pin 11
                                                           │
                                                          VTX

Confirmed VTX state ──> JTVTX DATA96 sender ── TCP 5760 ──> FC
```

## systemd

### `monkeysstab-rpi4.service`

- Unit `/etc/systemd/system/monkeysstab-rpi4.service`.
- User `pi`, supplementary groups `dialout` and `video`.
- Loads `/etc/default/monkeysstab-rpi4`.
- Working directory `/home/pi/monkeysStab_rpi4`.
- ExecStart: `scripts/run_system.sh`; restart on failure.
- Runtime owns camera, CV50 serial port and MAVLink router.

### `monkeysstab-web.service`

- User `pi`; Requires/After `monkeysstab-rpi4.service`.
- Starts `tools/web_service.py`.
- Uses runtime telemetry and manages RC10/RC11 workers and JTVTX OSD sender.
- Не перезапускать flight runtime ради изменений только Web UI.

## Environment snapshot

```ini
MONKEYS_CAMERA=/dev/video0
MONKEYS_CAMERA_YAML=/home/pi/monkeysStab_rpi4/config/ov7251_current_mount.yaml
MONKEYS_LUNA=/dev/ttyAMA4
MONKEYS_RANGE_PROTOCOL=corvon
MONKEYS_FC_UART=/dev/ttyAMA3
MONKEYS_FC_BAUD=460800
MONKEYS_FC=tcp://127.0.0.1:5760
MONKEYS_GEOMETRY_JSON=/home/pi/monkeysStab_rpi4/config/mount_geometry_rpi4.json
MONKEYS_LOCAL_GUI=0
MONKEYS_WEB_TELEMETRY_UDP_PORT=8766
MONKEYS_WEB_PREVIEW_PATH=/dev/shm/monkeysstab_vo_preview.jpg
```

Геометрия установки: `config/mount_geometry_rpi4.json`; камера: `config/ov7251_current_mount.yaml`.

## Runtime state и блокировки

- Run data: `~/monkeysStab_runs/<run-id>_OPTICAL_FLOW/`.
- Tramp transaction lock: `/tmp/monkeysstab_tramp_transaction.lock`.
- Confirmed VTX state: `/tmp/jtzero_vtx_state.json` (временный `/tmp`; после reboot восстанавливается read-only Tramp чтением).
- Preview: `/dev/shm/monkeysstab_vo_preview.jpg`.

## Порядок запуска

1. systemd запускает `monkeysstab-rpi4.service`.
2. `scripts/run_system.sh` поднимает MAVLink router на UART3 и optical-flow runtime.
3. Runtime читает OV7251 и CV50 и обменивается MAVLink с FC через TCP 5760.
4. Запускается `monkeysstab-web.service`.
5. Web service получает телеметрию, запускает RC10/RC11 workers и JTVTX sender.
6. Tramp операции сериализуются общей блокировкой и подтверждаются readback-ответом VTX.

## Диагностика

```bash
systemctl status monkeysstab-rpi4.service monkeysstab-web.service
journalctl -u monkeysstab-rpi4.service -n 100 --no-pager
journalctl -u monkeysstab-web.service -n 100 --no-pager
sudo fuser -v /dev/ttyAMA3 /dev/ttyAMA4
ls -l /dev/video0 /dev/ttyAMA3 /dev/ttyAMA4
```

Не менять параметры FC и не переназначать UART при диагностике Web UI. Не включать UART5 и не возвращать GPIO12 backend. Не выполнять power/frequency writes при старте или диагностике без явного запроса.
