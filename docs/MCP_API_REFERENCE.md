# Справочник MCP API и архитектуры безопасности OBD-MCP

Нативный сервер **Model Context Protocol (MCP)** (`protocolVersion: 2025-03-26`, JSON-RPC 2.0) работает непосредственно на ESP32-S3 и поддерживает два взаимозаменяемых транспорта поверх единого движка `McpServer::processJsonRpc()`:

1. **USB-C Serial (NDJSON / stdio):** по одному компактному JSON-RPC объекту на строку (`\n`), активируется автоматически при подключении к ПК (`Wi-Fi OFF`).
2. **Wi-Fi Streamable HTTP (`POST /mcp`):** активируется автоматически при питании от 12 В OBD без USB-C. Уведомления без поля `id` (например `notifications/initialized`) возвращают **HTTP `202 Accepted`** с пустым телом.

---

## 1. Поддерживаемые JSON-RPC 2.0 методы

* `initialize` — согласование версии протокола (`2024-*` / `2025-*`) и выдача `capabilities` / `serverInfo`.
* `notifications/initialized` (без `id`) — подтверждение инициализации (HTTP `202` по Wi-Fi, тишина по USB-Serial).
* `ping` — keepalive (`{}` в `result`).
* `tools/list` — список всех 11 MCP-инструментов (6 Read-Only Этапа 1 + 5 инструментов Этапа 2) с JSON Schema и `annotations`.
* `tools/call` — вызов инструмента; результат возвращается в `result.content[0].text` (JSON) с флагом `result.isError`.

---

## 2. Инструменты Этапа 1 (`READ_ONLY`)

### 2.1 `get_adapter_status`
Возвращает диагностику аппаратной части, шины CAN, политики безопасности и сети.
* **Аргументы:** нет (`{}`).
* **Ключевые поля ответа:**
  * `active_transport`: `"USB_SERIAL_MCP"` или `"WIFI_HTTP_MCP"`
  * `spi.ok`, `spi.osc_register_0xE00` (норма: `"0x00000460"`), `spi.osc_ready`
  * `crystal.detected` (`"20 MHz"` / `"40 MHz"`), `crystal.measured_mhz`, `crystal.citbc_delta_ticks`
  * `can.initialized`, `can.status`, `can.rec`, `can.tec`, `can.tx_frames`, `can.rx_frames`
  * `security.mode` (`"READ_ONLY"`), `security.blocked_tx_count`, `security.last_block_reason`
  * `network.wifi_enabled`, `network.wifi_mode`, `network.ip`, `network.mcp_url`

### 2.2 `set_simulation_mode`
Переключает источник данных между встроенным симулятором 2017 Toyota Yaris Hybrid и физической шиной CAN.
* **Аргументы:**
  * `enabled` (`boolean`, обязательный): `true` — симулятор (по умолчанию при старте), `false` — живая CAN-шина `MCP2518FD`.

### 2.3 `get_yaris_hybrid_status`
Опрашивает HV Control ECU (`0x7E2 → 0x7EA`) по откалиброванной на живой 2017 Toyota Yaris Hybrid карте `Mode 0x21 / 0x01` поверх ISO-TP (`21 81`, `21 95`, `21 98`, `01 5B`, `21 87`, `21 70`, `21 71`, `21 74`, `21 61`, `21 62`, `01 42` с fallback на `21 75 / 1000`).
* **Аргументы:**
  * `include_raw` (`boolean`, опциональный): добавить счётчик принятых ISO-TP кадров `isotp_frames_received`.
* **Возвращает:**
  * `hv_battery_soc_percent` — реальный заряд ВВБ (`01 5B`, %)
  * `hv_battery.block_voltages_v` — напряжения 10 NiMH блоков (`21 81`, 20 модулей, 144 В номинал)
  * `hv_battery.block_resistances_mohm` — внутреннее сопротивление 10 NiMH блоков (`21 95`, мОм)
  * `hv_battery.pack_voltage_v`, `min_block_v` / `max_block_v`, `voltage_spread_v` (разброс), `spread_health`
  * `hv_battery.pack_current_a`, `pack_current_direction` — ток ВВБ (`21 98`, по Toyota Techstream: `< 0` зарядка, `> 0` разряд)
  * `hv_battery.delta_soc_percent`, `charge_limit_win_kw`, `discharge_limit_wout_kw`, `soc_after_ig_on_percent`, `soc_max_percent`, `soc_min_percent` — лимиты и статистика SOC (`21 98`)
  * `hv_battery_temperatures_c` — воздух на впуске + 3 датчика внутри ВВБ (`21 87`, °C)
  * `inverter_temperatures_c` — температуры инвертора MG1 (`21 70`), инвертора MG2 (`21 71`) и повышающего преобразователя (`21 74`, °C)
  * `boost_converter_voltages_v` — напряжения до (`vl_input_v`) и после (`vh_output_v`) повышающего преобразователя (`21 74`, В)
  * `motors` — температуры статоров и обороты MG1 (`21 61`) и MG2 (`21 62`)
  * `hv_battery.cooling_fan_voltage_v` / `cooling_fan_raw_21_8E` — напряжение вентилятора охлаждения ВВБ (`21 8E`, `raw × 20 / 255 В`)
  * `aux_12v_battery_v` — напряжение бортовой АКБ 12 В (`01 42`, В)
  * `vehicle_body.fuel_level_l`, `vehicle_body.outside_temp_c` — уровень топлива (`0x7C0 21 29 × 0.5 л`) и температура за бортом (`0x7C0 21 23 − 20 °C`)

### 2.4 `read_obd_pid`
Читает стандартный OBD-II `Mode 0x01` PID.
* **Аргументы:**
  * `pid` (`string` или `integer`, обязательный): например `"0x05"` (температура ОЖ), `"0x0C"` (обороты), `"0x0D"` (скорость), `"0x42"` (напряжение ЭБУ), `"0x5B"` (SOC ВВБ).
  * `tx_id` (`string`, опциональный, по умолчанию `"0x7DF"`): физический CAN ID ECU из белого списка (`"0x7E0"`, `"0x7E2"` и др.).

### 2.5 `read_dtcs`
Считывает ошибки со всех **11 ЭБУ** 2017 Toyota Yaris Hybrid: активные (`Mode 0x03`) и ожидающие (`Mode 0x07`) с `ECM (0x7E0)` и `HV ECU (0x7E2)`, а также текущие (`active`, `KWP 13 81`) и исторические (`history`, `KWP 13 82` / fallback `13 80`) коды шасси/кузова/безопасности (`P/C/B/Uxxxx`) с `ABS/VSC (0x7B0)`, `Cluster (0x7C0)`, `A/C (0x7C4)`, `SRS Airbag (0x780)`, `EPS (0x7A1)`, `TSS Camera (0x7D0)`, `TPMS (0x750/0x2A)`, `Main Body (0x750/0x40)` и `Entry & Start (0x750/0x90)`.
* **Аргументы:** нет (`{}`).

### 2.6 `query_isotp_readonly`
Универсальный Read-Only ISO-TP запрос (Single Frame TX + Single/Multi-Frame RX `FF → FC 0x30 → CF`, включая Toyota Extended Addressing через `ext_addr` на `0x750`).
* **Аргументы:**
  * `tx_id` (`string`, обязательный): 11-битный CAN ID из белого списка (`"0x7DF"`, `"0x7E0"`–`"0x7E7"`, `"0x7B0"`, `"0x7C0"`, `"0x7C4"`, а также строго Read-Only `"0x750"`, `"0x780"`, `"0x7A1"`, `"0x7D0"`).
  * `payload_hex` (`string`, обязательный): байты запроса, начинающиеся с разрешённого Read-Only SID (`0x01`, `0x02`, `0x03`, `0x07`, `0x09`, `0x0A`, `0x13`, `0x18`, `0x19`, `0x21`, `0x22`, `0x3E`).
  * `rx_id` (`string`, опциональный): ожидаемый CAN ID ответа (если не задан — автоматически `tx_id + 0x08`, либо `0x7E8..0x7EF` для `0x7DF`).
  * `ext_addr` (`string`, опциональный): байт субадреса для шлюза `0x750` (`"0x2A"` TPMS, `"0x40"` Main Body, `"0x90"` Entry & Start).
  * `timeout_ms` (`integer`, опциональный, `50..3000`, по умолчанию `450`).

---

## 3. Примеры запросов (PowerShell / `curl`)

```powershell
# Инициализация
Invoke-RestMethod -Method Post -Uri "http://obd-mcp.local/mcp" `
  -ContentType "application/json" `
  -Body '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-03-26","capabilities":{},"clientInfo":{"name":"cli","version":"1.0"}}}'

# Уведомление initialized (возвращает HTTP 202)
Invoke-WebRequest -Method Post -Uri "http://obd-mcp.local/mcp" `
  -ContentType "application/json" `
  -Body '{"jsonrpc":"2.0","method":"notifications/initialized"}' | Select-Object StatusCode

# Опрос Yaris Hybrid
Invoke-RestMethod -Method Post -Uri "http://obd-mcp.local/mcp" `
  -ContentType "application/json" `
  -Body '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"get_yaris_hybrid_status","arguments":{"include_raw":true}}}'

# Многокадровый ISO-TP запрос 21 81 на HV ECU (0x7E2 -> 0x7EA)
Invoke-RestMethod -Method Post -Uri "http://obd-mcp.local/mcp" `
  -ContentType "application/json" `
  -Body '{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"query_isotp_readonly","arguments":{"tx_id":"0x7E2","payload_hex":"21 81"}}}'
```

---

## 4. Инструменты Этапа 2 (`WriteManager`, `OBD_MCP_ENABLE_STAGE2_WRITES = 1`) и Wi-Fi OTA

Начиная с версии **`v2.0.0-stage2`** активирован модуль [`src/safety/WriteManager.{h,cpp}`](../src/safety/WriteManager.h) со всеми тремя обязательными предохранителями, а также добавлен защищённый **Wi-Fi OTA** (`POST /ota`).

### Три предохранителя Этапа 2
1. **Безопасный старт:** при каждой подаче питания/сбросе состояние не сохраняется в NVS — адаптер всегда стартует в `READ_ONLY`.
2. **Таймер разблокировки:** временный переход в `WRITE_ARMED` через `arm_write_mode(reason, timeout_sec)` (`5..120` сек) с автосбросом в `WriteManager::tick()` и мгновенным откатом через `disarm_write_mode`.
3. **Локальная проверка скорости внутри ESP32:** непосредственно перед отправкой любого кадра записи `WriteManager::authorizeWrite()` вызывает локальный опрос `Mode 0x01 PID 0x0D` и немедленно блокирует и разоружает запись, если скорость не равна строго **`0 км/ч`** или не читается.
4. **Изоляция `query_isotp_readonly`:** даже при активном `WRITE_ARMED` универсальный `query_isotp_readonly` пропускает **только Read-Only SID**; любые команды записи проходят исключительно через выделенные инструменты Этапа 2 ниже.

### 4.1 `arm_write_mode`
Временно переводит адаптер в `WRITE_ARMED` после локальной проверки `PID 0x0D == 0 км/ч`.
* **Аргументы:** `reason` (`string`, обязательный, ≥ 3 символа), `timeout_sec` (`integer`, опциональный, `5..120`, по умолчанию `30`).

### 4.2 `disarm_write_mode`
Мгновенно возвращает адаптер из `WRITE_ARMED` в строгий `READ_ONLY`.
* **Аргументы:** нет (`{}`).

### 4.3 `clear_dtcs` (`Mode 0x04`)
Сброс кодов ошибок DTC на `0x7DF` (по умолчанию), `0x7E0` (ECM) или `0x7E2` (HV ECU).
* **Аргументы:** `confirm` (`boolean`, обязательный, строго `true`), `tx_id` (`string`, опциональный, `"0x7DF"` / `"0x7E0"` / `"0x7E2"`).

### 4.4 `set_hv_battery_fan` (`Mode 0x30` на `0x7E2`)
Управление вентилятором охлаждения ВВБ 2017 Toyota Yaris Hybrid (`LID 0x81`, ступени `0..6`, где `0` = возврат к автоматике ЭБУ, `6` = максимум) с автоматической паузой на раскрутку (`650 мс`) и обратным чтением реального напряжения вентилятора через `21 8E` (`hv_fan_voltage_v = raw × 20 / 255 В`, ~`10.0 В` на ступени 4, ~`12.7 В` на ступени 6).
* **Аргументы:** `speed_step` (`integer`, обязательный, `0..6`).

### 4.5 `calibrate_abs_zero_point` (`Mode 0x31` на `0x7B0`)
Утилита калибровки нулевой точки датчика руля и датчика рыскания ABS/VSC (`0x7B0 → 0x7B8`).
* **Аргументы:**
  * `action` (`string`, обязательный): `"status"` (строго `READ_ONLY` — расшифрованные скорости 4 колёс `km/h`, угол руля `steering_angle_deg` с шагом `1.5°`, рыскание `yaw_rate_dps`, датчики тормозной системы ECB `21 04` + сырой hex) или `"start_calibration"` (`Mode 0x31`, требует `WRITE_ARMED`, `confirm: true`, ровной площадки и `P`).
  * `routine_id` (`string`, опциональный, по умолчанию `"0x01"`): байт локальной рутины `Mode 0x31`.
  * `confirm` (`boolean`, обязательный для `"start_calibration"`): строго `true`.

### 4.6 Безопасное обновление прошивки по Wi-Fi (`POST /ota`)
* Авторизация по заголовку `X-OTA-Password` (значение `OTA_PASSWORD` из `include/secrets.h`, по умолчанию `obdmcp2026`).
* Перед началом загрузки принудительно разоружает `WriteManager` в `READ_ONLY` и отказывает в прошивке (HTTP `409`), если живая шина сообщает скорость `> 0 км/ч`.
* Удобная заливка из терминала: `python3 tools/ota_flash.py --host http://obd-mcp.local --password obdmcp2026`.
