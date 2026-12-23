# MonkeysStab — Raspberry Pi 4

Документация конфигурации MonkeysStab на Raspberry Pi 4 Model B Rev 1.5.

Снимок: 2026-12-23. ОС: Debian GNU/Linux 13 (Trixie), aarch64. Kernel: `6.18.65+rpt-rpi-v8`.

- [Физическая распиновка 40-pin](PINOUT.md)
- [UART: назначения, конфликты и диагностика](UART_ARCHITECTURE.md)
- [Драйверы и интерфейсы](DRIVERS.md)
- [Архитектура и запуск](SYSTEM_ARCHITECTURE.md)

Статусы в документах: **подтверждено** — проверено в текущей ОС/процессах; **назначено конфигурацией** — следует из активных конфигурационных файлов; **требует физической проверки** — программное назначение известно, но проводка отдельно не подтверждалась.

## Web UI и внешний systemd-runtime

При работе Web Service с внешним systemd-runtime разрешены следующие POST-маршруты:
`/api/zero`, `/api/pilot-name`, `/api/fc/arm`, `/api/fc/disarm`,
`/api/fc/mode`, `/api/vtx/frequency`.

Управление FC через Web UI сохраняется: ARM, DISARM и переключение
режима полёта разрешены. Остальные POST-маршруты в этом режиме
блокируются, если не включены в allowlist Web Service.

ARM, DISARM и переключение режима полёта через Web UI разрешены
внешним режимом. Другие POST-маршруты блокируются, если не включены
в allowlist Web Service.
