# OBD-MCP — DIY OBD-II / ISO-TP / UDS адаптер с нативным MCP-сервером на ESP32-S3

Открытый проект DIY-адаптера автомобильной диагностики на базе **Seeed Studio XIAO ESP32S3** и CAN-FD контроллера **MCP2518FD + ATA6560** с **нативным сервером Model Context Protocol (MCP)** прямо на микроконтроллере.

Адаптер позволяет напрямую подключать AI-ассистентов и MCP-клиенты (Claude Desktop, Cursor, VS Code, Antigravity, MCP Inspector и др.) к автомобилю **без промежуточного ELM327-моста**, как по **USB-C (NDJSON / stdio)**, так и по **Wi-Fi (Streamable HTTP `POST /mcp`)**.

> [!IMPORTANT]
> **Статус прошивки — Этап 2 (`2.2.0-stage2`, полностью подтверждён на живой 2017 Toyota Yaris Hybrid):**
> При каждом включении адаптер стартует в строгом `READ_ONLY`. На живой машине подтверждены: опрос всех **11 ЭБУ** (`ECM`, `HV ECU`, `ABS/VSC`, `Cluster`, `A/C`, `SRS Airbag`, `EPS`, камера `Toyota Safety Sense PCS`, `TPMS`, `Main Body`, `Entry & Start`) с разделением `active / history` DTC (`KWP 13 81/82`), откалиброванные датчики руля/рыскания/тормозов ECB, управление вентилятором ВВБ (`Mode 0x30` + вольтаж `21 8E`), защищённый **Wi-Fi OTA (`POST /ota`, ~10 с)**, аппаратный фильтр `MCP2518FD` (`0x700..0x7FF`) и 14-минутный дорожный тест (`21 133` кадров CAN, `REC = 0, TEC = 0`).

---

## Возможности

* **Автоматическая самодиагностика при старте:**
  * Проверка SPI-связи с `MCP2518FD` через чтение регистра `OSC (0xE00)` (`0x00000460`, `OSCRDY = 1`) и `DEVID (0xE24)`.
  * Автоматическое измерение частоты кварца (`20` или `40 МГц`, а также `4 МГц × 10 PLL`) через встроенный 32-битный счётчик времени `CiTBC (0x010)` / `CiTSCON (0x014)` ровно за 20 мс и автоматическая настройка `ACAN2517FDSettings`.
* **Автоматическое переключение USB-C ↔ Wi-Fi (`AUTO_USB_PRIORITY`):**
  * **Подключён USB-C к компьютеру:** аппаратный детектор SOF-кадров ESP32-S3 (`USB_SERIAL_JTAG_FRAM_NUM_REG`) полностью выключает Wi-Fi (`WiFi.mode(WIFI_OFF)`) и включает нативный **MCP over USB-Serial (NDJSON JSON-RPC 2.0)** с чистым `Serial`.
  * **Питание от 12 В OBD без USB-C:** автоматически включается Wi-Fi — подключение в `WIFI_STA` к точке доступа ноутбука (таймаут 10 с), при неудаче — собственная точка доступа **`OBD-MCP`** (`192.168.4.1`), mDNS **`http://obd-mcp.local`**, веб-дашборд `GET /` и MCP `POST /mcp`.
  * **Горячее переключение:** при питании от 12 В выдергивание USB-C поднимает Wi-Fi через ~2.5 с; повторное подключение USB-C выключает Wi-Fi и возвращает USB-MCP.
* **Транспорт ISO-TP (`ISO 15765-2`):**
  * Single Frame TX/RX, обработка UDS `0x7F xx 0x78` (ResponsePending), приём многокадровых ответов (`First Frame` → автоматический `Flow Control 0x30` на физический адрес ECU → сборка `Consecutive Frames` с контролем порядкового номера `SN`).
* **Профиль 2017 Toyota Yaris Hybrid (XP130 / NHP130):**
  * Классический `CAN 2.0B` на 500 кбит/с, стандартные OBD-II `Mode 0x01 / 0x03 / 0x07 / 0x09` + фирменные расширенные запросы Toyota `Mode 0x21` к HV ECU (`0x7E2 → 0x7EA`), ECM (`0x7E0 → 0x7E8`), ABS/VSC (`0x7B0`), Combination Meter (`0x7C0`).
  * Встроенный **реалистичный симулятор Yaris Hybrid** (включён по умолчанию для тестов на столе без машины), генерирующий настоящие 8-байтовые CAN-кадры с многокадровой ISO-TP сегментацией.
* **Этап 2 (`WriteManager`, Wi-Fi OTA) и перспектива Этапа 3 (CAN-FD / UDS):**
  * `WriteManager` активен (`OBD_MCP_ENABLE_STAGE2_WRITES=1`) для сервисных процедур Toyota (`Mode 0x04`, `0x30`, `0x31`) со всеми тремя предохранителями (старт в `READ_ONLY`, временная разблокировка по таймеру и локальная проверка `PID 0x0D == 0 км/ч`), плюс защищённый Wi-Fi OTA (`POST /ota`).
  * `CanDriver` и `IsoTpTransport` готовы к Этапу 3 — переключению профиля `CAN 2.0B ↔ CAN-FD (500 кбит/с / 2 Мбит/с)` и универсальному `UDS (ISO 14229)` для автомобилей 2023–2026 годов.

---

## Быстрая схема сборки и пайки

Подробная пошаговая инструкция с BOM, фото-логикой перемычек, схемой защиты питания и чек-листом прозвонки мультиметром вынесена в отдельный документ:
👉 **[Полное руководство по сборке и пайке (`docs/HARDWARE_BUILD_GUIDE.md`)](docs/HARDWARE_BUILD_GUIDE.md)**

### Архитектура питания и шин

```mermaid
flowchart LR
    OBD16["OBD-II Pin 16 (+12 V)"] --> FUSE["Предохранитель 1 A"]
    FUSE --> DCDC["DC-DC Buck (5.15 V)"]
    DCDC -->|"напрямую 5.15 V"| CAN5V["MCP2518FD + ATA6560 (5V)"]
    DCDC -->|"SS24 (катодом к МК)"| XIAOV["XIAO ESP32S3 VUSB (5V)"]
    XIAO3V["XIAO ESP32S3 3V3"] -->|"логика SPI 3.3 V"| CAN3V["MCP2518FD (3V3)"]
    OBDGND["OBD-II Pin 4 + Pin 5"] --> GND["Общая шина GND (DC-DC, XIAO, CAN G)"]
    OBD6["OBD-II Pin 6 (CAN-H)"] <-->|"витая пара"| CANH["CAN-модуль H"]
    OBD14["OBD-II Pin 14 (CAN-L)"] <-->|"витая пара"| CANL["CAN-модуль L"]
```

### Таблица пайки SPI (`XIAO ESP32S3 ↔ MCP2518FD`)

| XIAO ESP32S3 (шелкография) | ESP32-S3 GPIO | Модуль MCP2518FD | Назначение |
| :--- | :--- | :--- | :--- |
| **`D3`** | `GPIO 4` | **`nCS` (CS)** | Chip Select SPI |
| **`D10` (`MOSI`)** | `GPIO 9` | **`SDI` (MOSI)** | Данные от МК к MCP2518FD |
| **`D9` (`MISO`)** | `GPIO 8` | **`SDO` (MISO)** | Данные от MCP2518FD к МК |
| **`D8` (`SCK`)** | `GPIO 7` | **`SCK`** | Тактирование SPI |
| **`D1`** | `GPIO 2` | **`INT`** | Прерывание (open-drain, active-low) |
| **`3V3`** | — | **`3V3`** | Питание 3.3 В логики SPI |
| **`GND`** | — | **`G` / `GND`** | Общая земля с OBD Pin 4 + Pin 5 |

> [!WARNING]
> **Обязательные проверки платы CAN-модуля перед включением:**
> 1. Перемычки **`P2`** (выбор уровня логики) и **`P3`** (терминатор 120 Ом) должны быть **разомкнуты**! В автомобильной шине OBD-II терминаторы уже установлены с завода; сопротивление между `H` и `L` на отключённом адаптере должно быть **~29 кОм**, а не 120 Ом.
> 2. Диод Шоттки **`SS24`** между выходом DC-DC (`5.15 В`) и `VUSB` платы XIAO должен быть впаян **катодом (полосой) к XIAO ESP32S3** — это исключает обратный ток с USB-C ноутбука в схему 5 В и защищает порт компьютера при отладке.
> 3. Выводы `INT1`, `INT0`, `CLK` на CAN-модуле не подключаются. Модуль LoRa (если шёл в комплекте с XIAO) должен быть отстёгнут.

---

## Структура проекта

```text
├── platformio.ini                   # Конфигурация PlatformIO (seeed_xiao_esp32s3, ACAN2517FD, ArduinoJson)
├── include/
│   ├── config.h                     # Распиновка, политика транспорта, регистры MCP2518FD, тайминги
│   ├── secrets.h.example            # Шаблон Wi-Fi учётных данных (в Git)
│   └── secrets.h                    # Ваши локальные Wi-Fi данные (в .gitignore, не попадает в Git)
├── src/
│   ├── main.cpp                     # Точка входа и автомат переключения USB-C ↔ Wi-Fi
│   ├── can/CanDriver.{h,cpp}        # Проверка SPI (OSC 0xE00), замер кварца (CiTBC), ACAN2517FD
│   ├── safety/SafetyPolicy.{h,cpp}  # Жёсткий белый список CAN ID и Read-Only сервисов
│   ├── safety/WriteManager.{h,cpp}  # Этап 2: 3 предохранителя записи (старт READ_ONLY, таймер, 0 км/ч)
│   ├── transport/IsoTpTransport.{h,cpp} # ISO 15765-2 (SF, FF → авто FC 0x30 → сборка CF)
│   ├── obd/ObdProtocol.{h,cpp}      # Mode 01, DTC Mode 03/07, Toyota Yaris Hybrid Mode 0x21
│   ├── sim/YarisSimulator.{h,cpp}   # Симулятор 2017 Toyota Yaris Hybrid (XP130) с реальным ISO-TP
│   ├── net/WifiManager.{h,cpp}      # STA (10 с, setSleep=false) → AP "OBD-MCP" + mDNS + stop()
│   ├── net/OtaManager.{h,cpp}       # Защищённый Wi-Fi OTA (POST /ota с паролем и проверкой 0 км/ч)
│   ├── net/UsbHostDetector.{h,cpp}  # Детектор USB-хоста по SOF-счётчику ESP32-S3
│   ├── util/Logger.{h,cpp}          # Управляемый Serial-логгер (отключается в режиме USB-MCP)
│   └── web/
│       ├── StatusPage.{h,cpp}       # HTML-дашборд GET / и JSON GET /api/status
│       ├── McpServer.{h,cpp}        # Единый JSON-RPC 2.0 движок + Streamable HTTP POST /mcp
│       └── UsbMcpTransport.{h,cpp}  # Построчный MCP (NDJSON) поверх USB-C Serial
├── tools/
│   ├── usb_mcp_bridge.py            # Лёгкий stdio ↔ COM мостик для подключения USB-C к MCP-клиенту
│   ├── ota_flash.py                 # Беспроводная прошивка firmware.bin по Wi-Fi OTA (POST /ota)
│   └── test_stage2_usb.py           # Автотест Этапа 2 и предохранителей безопасности по USB-C
├── cad/
│   ├── README.md                    # Инструкция по 3D-печати и таблице параметров SolidCraft
│   ├── v1_screws/                   # Корпус на 4 шурупах/винтах M3 (.sc, .json, .stl, .3mf, .step)
│   └── v2_glue/                     # Компактный корпус на замковом пазе под клей (.sc, .json, .stl, .3mf, .step)
└── docs/
    ├── HARDWARE_BUILD_GUIDE.md      # Подробное руководство по сборке, пайке и проверке питания
    ├── MCP_API_REFERENCE.md         # Спецификация MCP-инструментов, примеры JSON-RPC и план Этапа 2
    └── ROADMAP.md                   # Идеи развития: Этап 3 (CAN-FD/UDS), TPMS, тест ВВБ, веб-дашборд
```

---

## Сборка и прошивка (PlatformIO)

### 1. Подготовка учётных данных Wi-Fi
Скопируйте шаблон `include/secrets.h.example` в `include/secrets.h` и впишите SSID и пароль точки доступа (Hotspot) вашего ноутбука:

```cpp
// include/secrets.h (игнорируется .gitignore)
#define WIFI_STA_SSID     "YOUR_HOTSPOT_SSID"
#define WIFI_STA_PASSWORD "YOUR_HOTSPOT_PASSWORD"
```

*(Если файл `include/secrets.h` не создан, прошивка всё равно соберётся за счёт `#if __has_include("secrets.h")` и в Wi-Fi режиме автоматически поднимет собственную точку доступа `OBD-MCP` на `192.168.4.1`.)*

### 2. Установка зависимостей и прошивка
Установите [PlatformIO IDE (VS Code)](https://platformio.org/) или PlatformIO CLI (`pip install platformio`), подключите **XIAO ESP32S3** по USB-C и выполните:

```bash
pio run -t upload
```

> [!TIP]
> **Если XIAO ESP32S3 не видится или не входит в загрузчик:**
> Зажмите кнопку **`B` (BOOT)** на плате, кратко нажмите **`R` (RESET)** (или воткните USB-C с зажатой `B`), затем отпустите `B` и повторите `pio run -t upload`. После окончания прошивки нажмите один раз **`R` (RESET)** или переподключите USB-C, чтобы выйти из ROM-загрузчика в рабочую прошивку.

---

## Проверка на столе и подключение к MCP-клиенту

### Вариант А: Подключение по USB-C (Wi-Fi выключен автоматически)

1. **Быстрая ручная проверка SPI и кварца (без MCP-клиента):**
   Откройте Serial Monitor (`115200`, окончание строки `LF`), введите `status` и нажмите `Enter`. Плата ответит JSON-структурой с реальной диагностикой:
   * `"spi": { "ok": true, "osc_register_0xE00": "0x00000460", "osc_ready": true }`
   * `"crystal": { "detected": "20 MHz", "measured_mhz": 20 }` *(или `40 MHz`)*
   * `"can": { "initialized": true, "status": "READY (CAN 2.0B 500 kbps, 20 MHz)" }`
   * `"active_transport": "USB_SERIAL_MCP"`, `"wifi_enabled": false`.

2. **Подключение к MCP-клиенту через `tools/usb_mcp_bridge.py`:**
   Установите `pyserial`:
   ```bash
   pip install pyserial
   ```
   Добавьте сервер в конфиг MCP-клиента (скрипт сам находит XIAO ESP32S3 по VID `0x303A` и открывает порт с `DTR=True, RTS=False` без сброса платы):
   ```json
   {
     "mcpServers": {
       "obd-yaris-usb": {
         "command": "python",
         "args": ["<ПОЛНЫЙ_ПУТЬ_К_РЕПО>/tools/usb_mcp_bridge.py"]
       }
     }
   }
   ```

### Вариант Б: Беспроводной режим по Wi-Fi (питание 12 В OBD без USB-C)

1. Включите на ноутбуке мобильный Hotspot с SSID и паролем из `include/secrets.h` (либо не включайте — через 10 с адаптер сам создаст точку доступа **`OBD-MCP`**, пароль `obdmcp2026`, IP `192.168.4.1`).
2. Подайте питание `12 В` на разъём OBD-II **без кабеля USB-C** (или отсоедините USB-C — через 2.5 с Wi-Fi запустится автоматически).
3. Откройте веб-страницу статуса: `http://obd-mcp.local/` (или `http://192.168.4.1/`).
4. Подключите MCP-клиент по Streamable HTTP:
   ```json
   {
     "mcpServers": {
       "obd-yaris-wifi": {
         "type": "http",
         "url": "http://obd-mcp.local/mcp"
       }
     }
   }
   ```

*(Если хотите одновременно использовать Wi-Fi `http://obd-mcp.local/` и смотреть текстовые логи по USB-C, поменяйте `kTransportPolicy` в `include/config.h` на `TransportPolicy::WIFI_ONLY`.)*

---

## Доступные MCP-инструменты (11 инструментов: Этап 1 + Этап 2)

Подробные схемы аргументов и примеры JSON-RPC: **[`docs/MCP_API_REFERENCE.md`](docs/MCP_API_REFERENCE.md)**

| Инструмент | Назначение |
| :--- | :--- |
| `get_adapter_status` | Статус SPI (`OSC 0xE00`), измеренная частота кварца (`CiTBC`), состояние CAN (`REC`/`TEC`), режим безопасности (`READ_ONLY`), активный транспорт (USB/Wi-Fi), IP и счётчик заблокированных кадров |
| `set_simulation_mode` | Переключение между встроенным симулятором Yaris Hybrid (`true`, по умолчанию) и живой CAN-шиной автомобиля (`false`) |
| `get_yaris_hybrid_status` | Опрос HV ECU (`0x7E2`) + приборки (`0x7C0`): SOC ВВБ (`01 5B`), напряжения (`21 81`) и сопротивления (`21 95`) 10 NiMH блоков, `delta V`, ток и лимиты `WIN`/`WOUT` (`21 98`), температуры ВВБ (`21 87`), инверторов и конвертера + `VL`/`VH` (`21 70`/`71`/`74`), моторов MG1/MG2 (`21 61`/`62`), 12 В АКБ (`01 42`), напряжение вентилятора ВВБ (`21 8E`), уровень топлива (`0x7C0 21 29`, л) и температура за бортом (`0x7C0 21 23`, °C) |
| `read_obd_pid` | Чтение стандартного OBD-II PID `Mode 0x01` (например `0x05`, `0x0C`, `0x0D`, `0x42`, `0x5B`) |
| `read_dtcs` | Полный скан **11 ЭБУ** (`ECM`, `HV ECU`, `ABS/VSC`, `Cluster`, `A/C`, `SRS Airbag`, `EPS`, `TSS Camera`, `TPMS`, `Main Body`, `Entry & Start`) с разделением на `active`, `pending` и `history` DTC |
| `query_isotp_readonly` | Произвольный Read-Only ISO-TP запрос (включая Toyota Extended Addressing `ext_addr` на `0x750`) с автоприёмом многокадровых ответов (`FF → FC 0x30 → CF`) — всегда только чтение, даже в `WRITE_ARMED` |
| `arm_write_mode` | *(Этап 2)* Временная разблокировка `WRITE_ARMED` на `5..120` с после локальной проверки `PID 0x0D == 0 км/ч` |
| `disarm_write_mode` | *(Этап 2)* Мгновенный возврат в строгий `READ_ONLY` |
| `clear_dtcs` | *(Этап 2)* Сброс DTC (`Mode 0x04` на `0x7DF`/`0x7E0`/`0x7E2`, требует `WRITE_ARMED` + `confirm: true` + `0 км/ч`) |
| `set_hv_battery_fan` | *(Этап 2)* Тест вентилятора ВВБ (`Mode 0x30 LID 0x81` на `0x7E2`, ступени `0..6` + обратное чтение напряжения вентилятора `21 8E` в вольтах) |
| `calibrate_abs_zero_point` | *(Этап 2)* Чтение расшифрованных датчиков ABS/VSC (`action="status"`, `READ_ONLY`: угол руля °, рыскание °/с, скорости 4 колёс, датчики тормоза ECB) и запуск калибровки `Mode 0x31` на `0x7B0` |

---

## Безопасность

* При каждом включении адаптер стартует в **`READ_ONLY`**.
* Проверка `SafetyPolicy::validateCanTxFrame()` выполняется на **каждом** исходящем кадре внутри `CanDriver::sendFrame()`.
* **Разрешённые TX CAN ID:** `0x7DF`, `0x7E0–0x7E7`, `0x7B0`, `0x7C0`, `0x7C4`, а также строго `READ_ONLY` (без права записи даже в `WRITE_ARMED`): `0x780` (SRS Airbag), `0x7A1` (EPS), `0x7D0` (камера Toyota Safety Sense), `0x750` (шлюз Extended Addressing: `0x2A` TPMS, `0x40` Main Body, `0x90` Entry & Start).
* **Разрешённые Read-Only сервисы:** `0x01`, `0x02`, `0x03`, `0x07`, `0x09`, `0x0A`, `0x13`, `0x18`, `0x19`, `0x21`, `0x22`, `0x3E` (+ ISO-TP Flow Control `0x30–0x32` на физические ECU из белого списка).
* В режиме `READ_ONLY` любые попытки отправить `Mode 0x04` (сброс DTC), `Mode 0x30` (управление вентилятором), `Mode 0x31` (калибровка) или любой неразрешённый CAN ID блокируются с флагом `"blocked_by_safety": true`.
* Даже при активном `WRITE_ARMED` универсальный `query_isotp_readonly` пропускает **только Read-Only SID**, блоки `SRS/EPS/TSS/0x750` всегда остаются строго `READ_ONLY`, а опасные сервисы вроде `Mode 0x2E` (кодирование/EEPROM) заблокированы всегда.

---

## Текущий прогресс и дорожная карта

- [x] **Этап 1 (`v1.1.0-stage1`):** стендовый тест USB-C, автономный 12 В Wi-Fi, калибровка Toyota Yaris Hybrid `Mode 0x21/0x01`, 14-минутный дорожный тест (`21 133` кадров CAN, `REC=0, TEC=0`).
- [x] **Этап 2 (`v2.2.0-stage2`):** `WriteManager` с 3 предохранителями, живой тест `set_hv_battery_fan` (`Mode 0x30` + вольтаж `21 8E`), защищённый **Wi-Fi OTA (`POST /ota`)** проверен прямо в машине, фикс USB `HWCDC` (16 КБ TX) и аппаратный фильтр `MCP2518FD` (`0x700..0x7FF`) + защита от застрявшего `INT`, полный скан **11 ЭБУ Yaris** (`ECM`, `HV`, `ABS`, `Cluster`, `A/C`, `SRS`, `EPS`, камера `TSS PCS`, `TPMS`, `Main Body`, `Entry & Start`) + расшифровка руля, тормозов ECB, топлива и температуры.
- [ ] **Этап 3 и дальнейшие идеи:** переключение профиля `CAN 2.0B ↔ CAN-FD (500k/2M)`, универсальные UDS-инструменты (`Mode 0x22`, `Mode 0x19`), живой TPMS (`0x750/0x2A`), нагрузочный тест здоровья ВВБ, Freeze Frame / I/M Readiness и офлайн веб-дашборд — подробнее см. **[`docs/ROADMAP.md`](docs/ROADMAP.md)**.

---

## 3D-печатные корпуса (SolidCraft, параметрические)

В папке **[`cad/`](cad/README.md)** лежат две готовые к бесподдержечной 3D-печати версии корпуса-раскладушки под стандартный чёрный OBD-II J1962M штекер (с зажимом в периметральную канавку `wall_front = 1.8 мм`), вырезом только под USB-C и внутренним подиумом-упором для `XIAO ESP32S3` (без вырезов под LED):

* **Версия 1 (`cad/v1_screws/`):** на 4 потайных шурупах/винтах M3 + боковые направляющие (`56 × 78 × 26 мм`).
* **Версия 2 (`cad/v2_glue/`):** компактная без винтов на П-образном замковом пазе под склейку (`48.4 × 76 × 26 мм`).

| Версия 1 — 4× M3 (в сборе) | Версия 1 — внутри (`BottomShell`) | Версия 2 — паз под клей (`BottomShell`) |
| :---: | :---: | :---: |
| ![v1 iso](cad/v1_screws/preview_iso.png) | ![v1 bottom](cad/v1_screws/preview_bottom_iso.png) | ![v2 bottom](cad/v2_glue/preview_bottom_iso.png) |

Все ключевые размеры (`obd_neck_w`, `obd_neck_h`, `wall_front`, `body_w`, `body_l`, `body_h`, `usb_w`, `usb_h`, `lip_clear`) параметрические и легко настраиваются в SolidCraft перед экспортом STL/3MF. Рекомендуемый материал для салона авто — **PETG / ASA / ABS**.

---

## Лицензия

Проект распространяется под лицензией [MIT](LICENSE). Используйте с автомобилем на свой страх и риск — всегда начинайте тестирование с `READ_ONLY` и на неподвижном автомобиле.
