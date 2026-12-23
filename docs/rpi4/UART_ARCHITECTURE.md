# UART на Raspberry Pi 4: назначения и конфликты

## Активная конфигурация

`/boot/firmware/config.txt` содержит:

```ini
enable_uart=1
dtoverlay=disable-bt
dtoverlay=uart3
dtoverlay=uart4
# dtoverlay=uart5 — выключен
```

`/etc/default/monkeysstab-rpi4`:

```ini
MONKEYS_LUNA=/dev/ttyAMA4
MONKEYS_RANGE_PROTOCOL=corvon
MONKEYS_FC_UART=/dev/ttyAMA3
MONKEYS_FC_BAUD=460800
MONKEYS_FC=tcp://127.0.0.1:5760
```

| Linux device | Физический UART | Пины | Владелец / назначение |
|---|---|---|---|
| `/dev/ttyAMA3` | UART3 | pin 7 GPIO4 TXD3; pin 29 GPIO5 RXD3 | FC, MAVLink router, 460800 baud |
| `/dev/ttyAMA4` | UART4 | pin 24 GPIO8 TXD4; pin 21 GPIO9 RXD4 | Corvon CV50, optical-flow runtime |
| `/dev/ttyAMA0` | UART0 | обычно pin 8 GPIO14 TXD0; pin 10 GPIO15 RXD0 | `/dev/serial0` alias; в снимке приложением не занят |
| `/dev/ttyS0` | serial8250 | зависит от pinmux | в снимке приложением не занят |

Подтверждённые sysfs paths: UART3 — `.../fe201600.serial/.../ttyAMA3`; UART4 — `.../fe201800.serial/.../ttyAMA4`; UART0 — `.../fe201000.serial/.../ttyAMA0`. Не определяйте физический UART только по суффиксу `ttyAMA*`.

## MAVLink и CV50

1. FC соединён с UART3; `tools/mavlink_wifi_router.py` открывает `/dev/ttyAMA3` на 460800 baud.
2. Router предоставляет TCP `127.0.0.1:5760` и UDP `14550`.
3. `monkeysstab_optical_flow` подключается к FC через `tcp://127.0.0.1:5760`, не открывая FC UART напрямую.
4. CV50 назначен на `/dev/ttyAMA4`, протокол `corvon`; этот порт занят optical-flow runtime.
5. Скорость CV50 не задана в EnvironmentFile; перед изменением проверять реализацию Corvon reader.

## Почему возникали конфликты

- Linux `ttyAMA` numbering зависит от включённых UART и Device Tree overlays.
- UART3 использует GPIO4/5; UART4 — GPIO8/9; UART5 — GPIO12/13.
- Overlay меняет pinmux; альтернативные функции на тех же контактах могут конфликтовать.
- В старых скриптах остались `/dev/ttyAMA0`, `/dev/ttyAMA2`, `/dev/ttyAMA5` и упоминания GPIO12. Это не текущая схема.
- В `scripts/run_system.sh` есть диагностическая строка про `/dev/ttyAMA0`, но активная переменная `MONKEYS_FC_UART` указывает `/dev/ttyAMA3`. Источник истины — EnvironmentFile и фактический процесс.
- Один UART нельзя одновременно открывать router и другим процессом.

## Не менять без отдельного согласования

- Не менять UART3 и UART4 местами.
- Не переводить FC на `/dev/ttyAMA0` только потому, что `/dev/serial0` указывает туда.
- Не включать UART5 и не возвращать старый GPIO12/UART Tramp backend.
- Не запускать второй router или serial terminal на активном UART.
- Не менять параметры FC для диагностики UART.

## Безопасная диагностика

```bash
readlink -f /dev/serial0
ls -l /dev/ttyAMA* /dev/ttyS* 2>/dev/null
udevadm info -q path -n /dev/ttyAMA3
udevadm info -q path -n /dev/ttyAMA4
sudo fuser -v /dev/ttyAMA3 /dev/ttyAMA4
grep -nEi 'uart|serial|dtoverlay|enable_uart' /boot/firmware/config.txt
```

Источники: [Raspberry Pi UART configuration](https://www.raspberrypi.com/documentation/computers/configuration.html), [BCM2711 peripheral assignments](https://pip-assets.raspberrypi.com/categories/545-raspberry-pi-4-model-b/documents/RP-008248-DS-1-bcm2711-peripherals.pdf).
