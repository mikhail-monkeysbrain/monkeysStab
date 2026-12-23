# Raspberry Pi 4 — физическая распиновка

Номера ниже — **физические номера контактов 40-pin разъёма**, не номера BCM GPIO.

## Подключения MonkeysStab

| Физический pin | BCM GPIO | Функция | Назначение / статус |
|---:|---:|---|---|
| **7** | **GPIO4** | UART3 TXD | FC. **Красный провод FC подключён к физическому pin 7.** |
| **29** | **GPIO5** | UART3 RXD | FC. **Белый провод FC подключён к физическому pin 29.** |
| **24** | **GPIO8** | UART4 TXD | UART4, назначенный Corvon CV50 в текущей конфигурации. |
| **21** | **GPIO9** | UART4 RXD | UART4, назначенный Corvon CV50 в текущей конфигурации. |
| **11** | **GPIO17** | GPIO | IRC Tramp one-wire сигнал к VTX. |

Цветовую маркировку FC не переопределять: красный — pin 7; белый — pin 29. Не выводить назначение цвета из TX/RX. Для CV50 программно выбран `/dev/ttyAMA4`; физическая пара UART4 — pins 24/21. Ориентацию проводов на стороне датчика сверять с маркировкой датчика. Для Tramp требуется общая земля Pi и VTX; конкретный GND-pin в текущем снимке не зафиксирован.

## Полная таблица 40-pin

| Pin | Сигнал | Pin | Сигнал |
|---:|---|---:|---|
| 1 | 3V3 | 2 | 5V |
| 3 | GPIO2 / SDA1 | 4 | 5V |
| 5 | GPIO3 / SCL1 | 6 | GND |
| 7 | GPIO4 / UART3 TXD | 8 | GPIO14 / UART0 TXD |
| 9 | GND | 10 | GPIO15 / UART0 RXD |
| 11 | GPIO17 / Tramp | 12 | GPIO18 / PWM0 / PCM_CLK |
| 13 | GPIO27 | 14 | GND |
| 15 | GPIO22 | 16 | GPIO23 |
| 17 | 3V3 | 18 | GPIO24 |
| 19 | GPIO10 / SPI0 MOSI | 20 | GND |
| 21 | GPIO9 / UART4 RXD / SPI0 MISO | 22 | GPIO25 |
| 23 | GPIO11 / SPI0 SCLK | 24 | GPIO8 / UART4 TXD / SPI0 CE0 |
| 25 | GND | 26 | GPIO7 / UART3 RTS* |
| 27 | GPIO0 / ID_SD | 28 | GPIO1 / ID_SC |
| 29 | GPIO5 / UART3 RXD | 30 | GND |
| 31 | GPIO6 / UART3 CTS* | 32 | GPIO12 / UART5 TXD* |
| 33 | GPIO13 / UART5 RXD* | 34 | GND |
| 35 | GPIO19 / PCM_FS | 36 | GPIO16 |
| 37 | GPIO26 | 38 | GPIO20 / PCM_DIN |
| 39 | GND | 40 | GPIO21 / PCM_DOUT |

`*` UART3 CTS/RTS не включены текущим overlay без параметра `ctsrts`. UART5 overlay выключен; GPIO12/13 не являются активным Tramp-интерфейсом.

## Электрические ограничения

- GPIO Raspberry Pi — логика **3,3 В**. Не подавать 5 В на GPIO.
- 5V/3V3 — питание, не сигнальные GPIO.
- UART4 использует GPIO8/9, имеющие альтернативные функции SPI0 CE0/CE1; конфликтующие функции одновременно не назначать.
- Перед переподключением отключать питание Pi и периферии.

Источники: [Raspberry Pi UART configuration](https://www.raspberrypi.com/documentation/computers/configuration.html), [BCM2711 peripherals](https://pip-assets.raspberrypi.com/categories/545-raspberry-pi-4-model-b/documents/RP-008248-DS-1-bcm2711-peripherals.pdf).
