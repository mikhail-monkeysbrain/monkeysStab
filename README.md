# MonkeysStab — Radxa ROCK 5C

## 1. Назначение ветки radxa+maten

Вариант MonkeysStab для Radxa ROCK 5C (RK3588, ARM64)
с управлением GEPRC MATEN 3.3G 5W VTX PRO по IRC Tramp.

Компоненты:
- C++ Optical Flow runtime;
- Virtual Rangefinder;
- MAVLink router и Web UI;
- GEPRC MATEN 3.3G 5W VTX PRO;
- IRC Tramp через GPIO22;
- RC10 — управление частотой VTX;
- RC11 — управление мощностью VTX;
- отдельный JTZero VTX OSD daemon.

SmartAudio из базовой ветки radxa в этой конфигурации
не используется.

## 2. Проверенное окружение

| Компонент | Значение |
|---|---|
| SBC | Radxa ROCK 5C |
| SoC | RK3588 |
| ОС | Debian 12 Bookworm |
| Kernel | 6.1.43-15-rk2312 |
| Архитектура | aarch64 |
| OpenCV | 4.6.0 |
| C++ | C++17 |
| Пользователь сервиса | vio |
| Web UI | TCP 8080 |
| MAVLink router | TCP 5760 |
| Mission Planner | UDP 14550 |
| Python | 3.11 |
| Pymavlink | 2.4.50 |

Проверенный образ: Debian Bookworm KDE для ROCK 5C.

Другие образы и версии ядра требуют отдельной проверки.

## 3. Интерфейсы оборудования

| Назначение | Интерфейс |
|---|---|
| Corvon CV50 | /dev/ttyS6 |
| Flight Controller | /dev/ttyS8, 460800 baud |
| GEPRC MATEN 3.3G 5W VTX PRO | GPIO22, IRC Tramp |
| Камера | USB V4L2 |

Управление VTX выполняется программным однопроводным
интерфейсом IRC Tramp через GPIO22.

Аппаратный UART7 SmartAudio и протокол SmartAudio V2.1
в данной конфигурации не используются.

Bridge взаимодействует с установленными привилегированными
Tramp wrappers, а не обращается к GPIO напрямую.

## 4. Подготовка чистого образа

Выполнять от административного пользователя Radxa.

Установить Git и необходимые базовые инструменты:

```bash
sudo apt update
sudo apt install -y git sudo curl ca-certificates
```

Создать пользователя vio, если он отсутствует:

```bash
id vio >/dev/null 2>&1 || sudo useradd -m -s /bin/bash vio
sudo usermod -aG dialout,video vio
```

Скачать исходники:

```bash
sudo -u vio -H git clone \
    --branch radxa+maten \
    --single-branch \
    https://github.com/mikhail-monkeysbrain/monkeysStab.git \
    /home/vio/monkeysStab_radxa

cd /home/vio/monkeysStab_radxa
```

## 5. Настройка Device Tree

Открыть утилиту настройки Radxa:

```bash
sudo rsetup
```

Активировать UART overlays:

- UART6-M1;
- UART7-M2;
- UART8-M0.

На проверенном образе эти overlays находятся в:

```text
/boot/dtbo/rk3588-uart6-m1.dtbo
/boot/dtbo/rk3588-uart7-m2.dtbo
/boot/dtbo/rk3588-uart8-m0.dtbo
```

Проверить их наличие:

```bash
ls -l /boot/dtbo/rk3588-uart{6-m1,7-m2,8-m0}.dtbo
grep fdtoverlays /boot/extlinux/extlinux.conf
```

Проверенная строка загрузчика:

```text
fdtoverlays /boot/dtbo/rk3588-uart8-m0.dtbo /boot/dtbo/rk3588-uart6-m1.dtbo /boot/dtbo/rk3588-uart7-m2.dtbo
```

Если требуется ручное добавление overlays, предварительно
сохранить резервную копию extlinux.conf и не удалять
остальные используемые overlays.

После настройки перезагрузить ROCK 5C:

```bash
sudo reboot
```

Проверить интерфейсы:

```bash
ls -l /dev/ttyS6 /dev/ttyS7 /dev/ttyS8
```

> **Важно для radxa+maten:** приведённый ниже `install.sh`
относится к базовой конфигурации `radxa`. Он устанавливает
SmartAudio-компоненты и старый OSD sender. Не используйте
его для обновления действующей системы MATEN: он не
устанавливает новую Tramp-интеграцию и отдельную службу
`jtzero-vtx-osd.service`.

## 6. Автоматическая установка базовой ветки radxa

Установщик предназначен для чистого образа, на котором
производственный runtime ещё не запущен.

```bash
cd /home/vio/monkeysStab_radxa
sudo bash deploy/radxa/install.sh
```

Установщик:

1. Устанавливает системные зависимости.
2. Загружает MAVLink C headers.
3. Компилирует нативный C++ runtime для aarch64.
4. Компилирует fc_control.
5. Компилирует SmartAudio backend RK3588.
6. Устанавливает привилегированные помощники.
7. Создаёт Python venv для OSD.
8. Устанавливает JTVTX sender.
9. Настраивает общий transaction lock.
10. Устанавливает systemd unit.

Установщик не запускает полётный runtime самостоятельно.

## 7. Компиляция и запуск кешированного полётного рантайма

### 7.1. Установка зависимостей на чистом образе Radxa

Проверенное окружение: Debian 12 Bookworm, ARM64,
RK3588, OpenCV 4.6.0.

```bash
sudo apt-get update

sudo apt-get install -y \
    build-essential g++ pkg-config libopencv-dev \
    git curl ca-certificates sudo util-linux \
    python3 python3-venv python3-serial \
    python3-opencv python3-numpy python3-tk \
    v4l-utils gpiod device-tree-compiler
```

### 7.2. Создание пользователя

Если пользователь vio ещё не существует:

```bash
sudo adduser vio
sudo usermod -aG dialout,video vio
```

### 7.3. Скачивание проекта

Если репозиторий ещё не клонирован:

```bash
sudo -u vio -H git clone \
    --branch radxa+maten --single-branch \
    https://github.com/mikhail-monkeysbrain/monkeysStab.git \
    /home/vio/monkeysStab_radxa

cd /home/vio/monkeysStab_radxa
```

### 7.4. Загрузка зависимостей MAVLink

```bash
cd /home/vio/monkeysStab_radxa

sudo -u vio -H bash scripts/bootstrap_dependencies.sh
```

### 7.5. Компиляция кешированных бинарников

```bash
sudo -u vio -H bash deploy/radxa/build_runtime.sh
```

Скрипт автоматически компилирует оба варианта.

| Вариант | Бинарник |
|---|---|
| Standard | build/runtime_cache/monkeysstab_optical_flow |
| VA Shadow | build/runtime_cache/monkeysstab_optical_flow_va_v01 |

Проверка:

```bash
ls -lh build/runtime_cache/

sha256sum \
    build/runtime_cache/monkeysstab_optical_flow \
    build/runtime_cache/monkeysstab_optical_flow_va_v01
```

### 7.6. Эталонные контрольные суммы

На рабочей ROCK 5C 13.12.2026 подтверждено побайтовое
совпадение обоих пересобранных бинарников с рабочим кешем.

Standard:

```text
662a8ad1bf70fb5b5439fff4e53d5bfe24bc70213bc9688c88e86bd8cdfaa428
```

VA Shadow:

```text
a3e4a0ab63f9275052ac99cf2607c7ff7e2d0e0588d40a96bb75ed1e72a43b61
```

При использовании других версий GCC, библиотек и заголовков
контрольные суммы могут отличаться.

### 7.7. Выбор варианта рантайма

Рабочий вариант по умолчанию — va_shadow.

```bash
cd /home/vio/monkeysStab_radxa

echo va_shadow | sudo -u vio tee config/runtime_variant.txt
```

Для переключения на Standard:

```bash
echo standard | sudo -u vio tee config/runtime_variant.txt
```

Проверка текущего варианта:

```bash
cat config/runtime_variant.txt
```

VA Shadow дополнительно экспортирует диагностические кадры:

```text
/dev/shm/monkeysstab_va_frame.bin
```

Исходники VA Shadow:

```text
deploy/radxa/va_shadow/optical_flow_mavlink.cpp
deploy/radxa/va_shadow/va_async_export.hpp
deploy/radxa/va_shadow/va_frame_export.hpp
```

Общие заголовки находятся в src/.

### 7.8. Установка конфигурации radxa+maten

Полностью воспроизводимая автоматическая установка MATEN
в текущей версии репозитория пока не реализована.

`deploy/radxa/install.sh` предназначен для базовой ветки
`radxa`. Он устанавливает SmartAudio-компоненты и старый
OSD sender. Для MATEN его запуск не является процедурой
установки и не обеспечивает работоспособность VTX.

Для конфигурации MATEN необходимы:

- собранные и установленные Tramp wrappers
  `tramp_read_live` и `tramp_write_live`;
- правила sudoers, разрешающие bridge запускать wrappers
  через `sudo -n`;
- корректные права на файл состояния VTX;
- установленный `jtzero_vtx_osd_daemon.py`;
- отдельная systemd-служба `jtzero-vtx-osd.service`;
- корректные пути импорта `rock5c_tramp_driver.py`.

Эти компоненты не устанавливаются текущим `install.sh`.
До появления полной процедуры развёртывания установка
MATEN требует отдельной настройки перечисленных зависимостей.

### 7.9. Отключение автоматического сна

Для выделенной бортовой платы без необходимости спящего режима:

```bash
sudo systemctl mask \
    sleep.target \
    suspend.target \
    hibernate.target \
    hybrid-sleep.target \
    suspend-then-hibernate.target
```

### 7.10. Запуск и автозагрузка

После проверки аппаратной конфигурации на стенде:

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now monkeysstab.service
```

Проверка:

```bash
systemctl is-enabled monkeysstab.service
systemctl is-active monkeysstab.service

pgrep -af monkeysstab_optical_flow
pgrep -af mavlink_wifi_router
# Только для базовой ветки radxa:
pgrep -af jtzero_osd_sender_v2.py

sudo journalctl -u monkeysstab.service -n 100 --no-pager
```

Web UI:

```text
http://IP_ADDRESS:8080
```

Проверка после перезагрузки:

```bash
systemctl status monkeysstab.service --no-pager

curl -s http://127.0.0.1:8080/api/vtx/state \
    | python3 -m json.tool
```

При использовании кешированного бинарника необходимо
сохранять штатные проверки готовности оборудования.

Сборка проверена на рабочей ROCK 5C. Полная установка
на новом чистом образе требует отдельной проверки.

## 8. Настройка USB-камеры

Посмотреть доступные устройства:

```bash
v4l2-ctl --list-devices
ls -l /dev/v4l/by-id/
```

Проверенная камера:

```text
/dev/v4l/by-id/usb-Generic_HD_Camera_200901010001-video-index0
```

Если идентификатор другой, скорректировать MONKEYS_CAMERA
в systemd unit или его локальном override.

Перед запуском проверить:

- config/runtime.json;
- config/mount_geometry.json;
- config/ov7251_current_mount.yaml;
- config/fc_profile.json, если он используется;
- соответствие калибровки реально установленной камере;
- соответствие геометрии фактическому монтажу.

В текущей конфигурации hardware.conf выбирает OV7251,
но config/mount_geometry.json всё ещё содержит OV9281
и TF-Luna. Это известное расхождение конфигурации.
До согласования camera geometry, калибровки и реального
дальномера нельзя считать геометрию подтверждённой.
Не использовать старую калибровку как универсальную
для другой камеры или изменённой геометрии.

## 9. Запуск полётного runtime

Основной способ запуска — monkeysstab.service.

Проверить конфигурацию:

```bash
systemctl cat monkeysstab.service
```

Ожидаемые параметры:

```ini
User=vio
Group=vio
WorkingDirectory=/home/vio/monkeysStab_radxa
Environment=MONKEYS_FC_UART=/dev/ttyS8
Environment=MONKEYS_FC_BAUD=460800
Environment=MONKEYS_LUNA=/dev/ttyS6
Environment=MONKEYS_LOCAL_GUI=0
Environment=MONKEYS_WEB_PORT=8080
```

Дополнительные параметры из `deploy/radxa/hardware.conf`:

```ini
Environment=MONKEYS_CAMERA_YAML=/home/vio/monkeysStab_radxa/config/ov7251_current_mount.yaml
Environment=MONKEYS_FOCAL_SCALE=1.0
Environment=MONKEYS_FEATURE_ROI=0.0 0.0 1.0 1.0
Environment=MONKEYS_MAX_FEATURES=500
Environment=MONKEYS_RANGE_PROTOCOL=corvon
Environment=MONKEYS_RADXA_PREBUILT=0
Environment=MONKEYS_FAST_RESTART=1
ExecStartPre=-/usr/bin/timeout 15s /usr/bin/python3 /home/vio/monkeysStab_radxa/tools/vtx_startup_init.py
```

Параметры выше показывают содержимое hardware.conf;
фактическую активность drop-in необходимо проверять
по полному выводу `systemctl cat monkeysstab.service`.

MONKEYS_LUNA — историческое название переменной порта
дальномера, на данной платформе это Corvon CV50.

Первый запуск выполнять на стенде, без пропеллеров.

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now monkeysstab.service
```

Проверка:

```bash
systemctl is-enabled monkeysstab.service
systemctl is-active monkeysstab.service
sudo journalctl -u monkeysstab.service -n 100 --no-pager
```

Web interface:

```text
http://IP-АДРЕС-RADXA:8080
```

Штатная архитектура запускает web_service.py, MAVLink
router и C++ runtime. Физический UART8 принадлежит
только MAVLink router.

Сохранённый systemd unit соответствует испытанной
стендовой конфигурации. Наличие bench-переменных
не означает допуск системы к полёту: перед полётными
испытаниями должны быть проверены геометрия, параметры
FC, источники высоты и соответствие фактическому монтажу.

## 10. Использование заранее скомпилированного runtime

Готовый бинарник располагается в:

```text
build/runtime_cache/monkeysstab_optical_flow
```

В стандартном режиме run.sh может пересобирать runtime
перед запуском.

Для явного использования уже собранного бинарника
предусмотрена переменная USE_CACHED_BINARY=1.

При необходимости создать override:

```bash
sudo systemctl edit monkeysstab.service
```

Добавить:

```ini
[Service]
Environment=USE_CACHED_BINARY=1
```

Затем, на остановленном стенде:

```bash
sudo systemctl daemon-reload
sudo systemctl restart monkeysstab.service
```

USE_CACHED_BINARY позволяет использовать кеш,
не отключая штатные проверки в run.sh.

MONKEYS_FAST_RESTART=1 отдельно не включать без
необходимости: этот режим также пропускает preflight
аудиты.

После любых изменений C++ исходников обязательно
пересобрать кешированный бинарник.

## 11. SmartAudio — только базовая ветка radxa

```bash
cd /home/vio/monkeysStab_radxa

sudo -u vio mkdir -p build/radxa

sudo -u vio -H g++ \
    -O2 -std=c++17 -Wall -Wextra \
    deploy/radxa/smartaudio_rock5c_power_v21.cpp \
    -o build/radxa/smartaudio_rock5c
```

Системный бинарник устанавливается в:

```text
/usr/local/sbin/monkeysstab-smartaudio-gpiomem
```

Проверка через штатный драйвер:

```bash
sudo -u vio python3 tools/smartaudio_driver.py
```

Ожидается:

- ok: true;
- protocol: SMARTAUDIO_V21;
- crc_ok: true;
- подтверждённая частота;
- подтверждённая мощность.

В испытании получено 99 успешных ответов из 100.

## 12. Управление VTX

RC10 — управление частотой VTX.
RC11 — управление мощностью VTX.

### Таблица частот GEPRC MATEN

Драйвер `tools/rock5c_tramp_driver.py` содержит 48 позиций IRC Tramp:

| Канал | A | B | C | D | E | F |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 3083 | 3215 | 3170 | 3320 | 3310 | 3330 |
| 2 | 3114 | 3235 | 3190 | 3345 | 3330 | 3350 |
| 3 | 3145 | 3255 | 3210 | 3370 | 3355 | 3370 |
| 4 | 3176 | 3275 | 3230 | 3395 | 3380 | 3390 |
| 5 | 3207 | 3295 | 3250 | 3420 | 3405 | 3410 |
| 6 | 3238 | 3315 | 3270 | 3445 | 3430 | 3430 |
| 7 | 3269 | 3335 | 3290 | 3470 | 3455 | 3450 |
| 8 | 3300 | 3355 | 3310 | 3495 | 3480 | 3470 |

### Частоты, разрешённые HTTP bridge

`tools/vtx_web_bridge.py` использует отдельный allowlist
из 20 частот. Остальные частоты из таблицы драйвера
через HTTP API не принимаются.

| Бэнд | Каналы | Частоты, МГц |
|---|---|---|
| A | 1, 2, 3, 5, 6, 7 | 3083, 3114, 3145, 3207, 3238, 3269 |
| B | 3, 4, 5, 6, 7 | 3255, 3275, 3295, 3315, 3335 |
| C | 1 | 3170 |
| D | 2, 5, 8 | 3345, 3420, 3495 |
| E | 4, 5, 7, 8 | 3380, 3405, 3455, 3480 |
| F | 2 | 3350 |

### Разрешённая мощность

| Уровень RC11 | Мощность VTX, мВт |
|---:|---:|
| 1 | 25 |
| 2 | 200 |
| 3 | 1600 |
| 4 | 5000 |
| 5 | 5000 |

### Ограничения безопасности

RC10/RC11 используют проверку состояния DISARMED.
HTTP API `/api/vtx/frequency` и `/api/vtx/power` вызывают
bridge напрямую. Сам bridge не проверяет DISARMED и свежесть
телеметрии. Поэтому безопасность HTTP-команд в отношении
состояния DISARMED не гарантируется.

После записи bridge сравнивает запрошенное значение
с readback: частота — с `frequency_mhz`, мощность —
с `power_raw`. Это подтверждение зависит от корректной
работы внешних Tramp wrappers.

Использовать разрешённые частоты и мощности,
соответствующие требованиям места эксплуатации.

## 13. Старый OSD sender — только базовая ветка radxa

Для работы JTVTX необходима совместимая модифицированная
прошивка ArduPilot, поддерживающая этот элемент.

В Mission Planner:

```text
OSD1_JTVTX_EN = 1
```

Передача:

```text
MAVLink DATA96
Type 78
Payload: JV + version + band + channel + power_mW
```

Файл подтверждённого состояния:

```text
/home/vio/jtzero_vtx_state.json
```

Sender:

```text
/home/vio/jtzero_osd_sender_v2.py
```

Supervisor web_service.py автоматически запускает sender.

Проверка:

```bash
pgrep -af jtzero_osd_sender_v2.py
sudo tail -n 30 \
    /home/vio/monkeysStab_runs/jtzero_osd_sender_web.log
```

После включения необходимо получить свежее состояние VTX:

```bash
curl -s http://127.0.0.1:8080/api/vtx/state \
    | python3 -m json.tool
```

Это обновляет JSON для OSD. До первого чтения после
загрузки sender может использовать сохранённые данные
предыдущего сеанса.

## 13.1. MATEN OSD daemon

Для конфигурации `radxa+maten` используется отдельный daemon:

```text
tools/jtzero_vtx_osd_daemon.py
```

Daemon передаёт состояние VTX через MAVLink DATA96, type 78.
Для отображения требуется совместимая модифицированная
прошивка ArduPilot с поддержкой `OSD1_JTVTX_EN = 1`.

Служба `jtzero-vtx-osd.service` развёртывается отдельно.
Её unit-файл в текущем репозитории отсутствует; процедура
установки службы здесь не воспроизводима.

Драйвер `tools/rock5c_tramp_driver.py` содержит таблицу
частот и валидатор. Он не реализует GPIO-доступ.

`tools/vtx_web_bridge.py` вызывает внешние wrappers:

```text
/usr/local/libexec/monkeysstab/tramp_read_live
/usr/local/libexec/monkeysstab/tramp_write_live
```

Эти wrappers и отдельные правила sudoers для пользователя
`vio` должны быть установлены вне текущей процедуры
`deploy/radxa/install.sh`. Файл
`deploy/radxa/monkeysstab-vtx-radxa` относится к SmartAudio
и не является sudoers-конфигурацией MATEN.

Файл состояния VTX:

```text
/home/radxa/jtzero_vtx_state.json
```

Daemon работает от пользователя `vio`. Необходимо
обеспечить ему право чтения файла и прохода по каталогам
`/home/radxa`. Проверка на Radxa:

```bash
namei -l /home/radxa/jtzero_vtx_state.json
sudo -u vio test -r /home/radxa/jtzero_vtx_state.json
```

## 14. Проверка после перезагрузки — базовая ветка radxa

```bash
sudo reboot
```

После подключения по SSH:

```bash
systemctl is-active monkeysstab.service
systemctl is-enabled monkeysstab.service

ls -l /dev/ttyS6 /dev/ttyS7 /dev/ttyS8

pgrep -af jtzero_osd_sender_v2.py

sudo ss -lntp | grep -E '5760|8080'

curl -s http://127.0.0.1:8080/api/vtx/state \
    | python3 -m json.tool
```

Проверить статус FC:

```bash
cd /home/vio/monkeysStab_radxa
sudo -u vio bash scripts/fc_control.sh status
```

Проверить логи:

```bash
sudo journalctl -u monkeysstab.service -n 80 --no-pager
```

## 14.1. Проверка после перезагрузки — radxa+maten

После подключения по SSH проверить службы, daemon и API:

```bash
systemctl is-active monkeysstab.service
systemctl is-active jtzero-vtx-osd.service
pgrep -af jtzero_vtx_osd_daemon.py
sudo ss -lntp | grep -E '5760|8080'
curl -s http://127.0.0.1:8080/api/vtx/state | python3 -m json.tool
```

Проверить журналы:

```bash
sudo journalctl -u monkeysstab.service -n 80 --no-pager
sudo journalctl -u jtzero-vtx-osd.service -n 80 --no-pager
```

Проверить права daemon на файл состояния по разделу 13.1.
Активная служба сама по себе не подтверждает корректную
передачу данных на OSD.

## 15. Типовые ошибки

### Permission denied /tmp/monkeysstab_tramp_transaction.lock

```bash
sudo chown vio:vio /tmp/monkeysstab_tramp_transaction.lock
sudo chmod 0660 /tmp/monkeysstab_tramp_transaction.lock
```

Не создавать новый lock от root при штатной работе.

### SmartAudio privileged helper not installed — базовая ветка radxa

```bash
ls -l /usr/local/libexec/monkeysstab/
sudo -l -U vio
```

### Нет OSD

Для базовой ветки `radxa` проверить старый sender,
pymavlink venv и JSON состояния.

Для `radxa+maten` проверить `jtzero-vtx-osd.service`,
процесс `jtzero_vtx_osd_daemon.py`, доступ пользователя
`vio` к `/home/radxa/jtzero_vtx_state.json` и поддержку
`OSD1_JTVTX_EN` прошивкой FC.

### Нет готового C++ бинарника

Повторить сборку из раздела 7.

### Камера не обнаружена

```bash
v4l2-ctl --list-devices
ls -l /dev/v4l/by-id/
```

## 16. Известные ограничения

- В конфигурации `radxa+maten` используется GEPRC MATEN 3.3G 5W VTX PRO с IRC Tramp через GPIO22.
- RC10 управляет частотой VTX, RC11 — мощностью.
- `vtx_web_bridge.py` взаимодействует с привилегированными Tramp wrappers.
- Подтверждённое состояние VTX: `/home/radxa/jtzero_vtx_state.json`.
- `jtzero_vtx_osd_daemon.py` передаёт состояние VTX через MAVLink DATA96, type 78.
- `jtzero-vtx-osd.service` развёрнута отдельно на рабочей системе; unit-файл службы в репозитории отсутствует.
- Bridge зависит от внешних `tramp_read_live` и `tramp_write_live`; их установка и MATEN sudoers не автоматизированы текущим `install.sh`.
- Файл состояния находится в `/home/radxa/jtzero_vtx_state.json`, а daemon работает от `vio`; права на каталог и файл должны быть настроены отдельно.
- `hardware.conf` выбирает OV7251 и Corvon CV50, тогда как `config/mount_geometry.json` содержит OV9281 и TF-Luna. Геометрию нельзя считать согласованной без отдельной проверки.
- SmartAudio и `jtzero_osd_sender_v2.py` относятся к базовой ветке `radxa`, а не к конфигурации MATEN.
- Стендовые испытания не подтверждают готовность к полёту.

## 17. Обновление — только базовая ветка radxa

На остановленном стенде:

```bash
cd /home/vio/monkeysStab_radxa
sudo systemctl stop monkeysstab.service
sudo -u vio -H git pull --ff-only
sudo bash deploy/radxa/install.sh
sudo systemctl start monkeysstab.service
```

После обновления повторить проверку прочих компонентов
и аппаратного readback.



### Обновление конфигурации radxa+maten

Текущий репозиторий не содержит воспроизводимой процедуры
развёртывания MATEN: unit `jtzero-vtx-osd.service`,
Tramp wrappers и соответствующие sudoers устанавливаются
отдельно. Не используйте `deploy/radxa/install.sh` для
обновления действующей конфигурации MATEN. Перед обновлением
необходимо отдельно сверить `WorkingDirectory` и пути
фактически установленных служб с обновляемой копией репозитория.
