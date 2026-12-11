# Справочник MCP API и архитектуры безопасности OBD-MCP

Нативный сервер **Model Context Protocol (MCP)** (`protocolVersion: 2025-03-26`, JSON-RPC 2.0) работает непосредственно на ESP32-S3 и поддерживает два взаимозаменяемых транспорта поверх единого движка `McpServer::processJsonRpc()`:

1. **USB-C Serial (NDJSON / stdio):** по одному компактному JSON-RPC объекту на строку (`\n`), активируется автоматически при подключении к ПК (`Wi-Fi OFF`).
2. **Wi-Fi Streamable HTTP (`POST /mcp`):** активируется автоматически при питании от 12 В OBD без USB-C. Уведомления без поля `id` (например `notifications/initialized`) возвращают **HTTP `202 Accepted`** с пустым телом.

---

## 1. Поддерживаемые JSON-RPC 2.0 методы

* `initialize` — согласование версии протокола (`2024-*` / `2025-*`) и выдача `capabilities` / `serverInfo`.
* `notifications/initialized` (без `id`) — подтверждение инициализации (HTTP `202` по Wi-Fi, тишина по USB-Serial).
* `ping` — keepalive (`{}` в `result`).
* `tools/list` — список всех 6 инструментов Этапа 1 с JSON Schema и `annotations`.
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
  * `aux_12v_battery_v` — напряжение бортовой АКБ 12 В (`01 42`, В)

### 2.4 `read_obd_pid`
Читает стандартный OBD-II `Mode 0x01` PID.
* **Аргументы:**
  * `pid` (`string` или `integer`, обязательный): например `"0x05"` (температура ОЖ), `"0x0C"` (обороты), `"0x0D"` (скорость), `"0x42"` (напряжение ЭБУ), `"0x5B"` (SOC ВВБ).
  * `tx_id` (`string`, опциональный, по умолчанию `"0x7DF"`): физический CAN ID ECU из белого списка (`"0x7E0"`, `"0x7E2"` и др.).

### 2.5 `read_dtcs`
Считывает активные (`Mode 0x03`) и ожидающие (`Mode 0x07`) коды ошибок с ECM (`0x7E0`) и HV ECU (`0x7E2`) с автоматическим декодированием в стандартные коды `P/C/B/Uxxxx`.
* **Аргументы:** нет (`{}`).

### 2.6 `query_isotp_readonly`
Универсальный Read-Only ISO-TP запрос (отправка Single Frame + приём Single Frame или Multi-Frame `FF → FC 0x30 → CF`).
* **Аргументы:**
  * `tx_id` (`string`, обязательный): 11-битный CAN ID из белого списка (`"0x7DF"`, `"0x7E0"`–`"0x7E7"`, `"0x7B0"`, `"0x7C0"`, `"0x7C4"`).
  * `payload_hex` (`string`, обязательный): байты запроса, начинающиеся с разрешённого Read-Only SID, например `"21 81"`, `"09 02"`, `"22 F1 90"`.
  * `rx_id` (`string`, опциональный): ожидаемый CAN ID ответа (если не задан — автоматически `tx_id + 0x08`, либо `0x7E8..0x7EF` для `0x7DF`).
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

## 4. Архитектурный задел под Этап 2 (`WriteManager`)

Модуль [`src/safety/WriteManager.{h,cpp}`](../src/safety/WriteManager.h) уже встроен в `SafetyPolicy` и `main.cpp`, но отключён флагом компиляции `OBD_MCP_ENABLE_STAGE2_WRITES = 0`.

На Этапе 2 без переписывания CAN/ISO-TP/MCP ядра подключаются сервисные процедуры Toyota:
* `Mode 0x04` — сброс кодов ошибок DTC (`0x7DF` / `0x7E0` / `0x7E2`).
* `Mode 0x30` — управление вентилятором охлаждения ВВБ (`0x7E2`).
* `Mode 0x31` — калибровка нулевой точки руля и датчика рыскания (`0x7B0`).

Три обязательных предохранителя Этапа 2 уже заложены в `WriteManager`:
1. **Безопасный старт:** при каждой подаче питания/сбросе состояние не сохраняется в NVS — адаптер всегда стартует в `READ_ONLY`.
2. **Таймер разблокировки:** временный переход в `WRITE_ARMED` через отдельный инструмент `arm_write_mode(reason, timeout_sec)` (`5..120` сек) с автосбросом в `WriteManager::tick()`.
3. **Локальная проверка скорости внутри ESP32:** непосредственно перед отправкой любого кадра записи `WriteManager::authorizeWrite()` вызывает локальный опрос `Mode 0x01 PID 0x0D` (`ObdProtocol::queryVehicleSpeedCallback`) и немедленно блокирует и разоружает запись, если скорость не равна строго **`0 км/ч`** или не читается.
