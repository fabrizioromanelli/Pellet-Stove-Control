# Other Micronova boards and known issues

The register map of the firmware comes from a Micronova N100 (Palazzetti Ecofire Violetta 7). Other Micronova boards, and even the N100 firmwares that other stove makers install, can use different register addresses, a different command to switch the stove on, and different voltages on the serial connector.
This page collects what has been found so far on other boards: register maps, working integrations and the issues that are still open.

The protocol is the same on every board below that has answered so far (1200 baud 8N2 on a single wire, `[opcode, address]` reads and `[opcode, address, value, checksum]` writes, see the [README](../README.md#protocol-for-micronova-controller-interface)): only the register map and the electrical details change. The Klover L023_8 has never answered yet, so nothing is confirmed on that board.

- [Summary](#summary)
- [Using ESPHome with the interface board](#using-esphome-with-the-interface-board)
- [Micronova I023 (I023_6, hydro)](#micronova-i023-i023_6-hydro)
- [Micronova N100 with a different register map](#micronova-n100-with-a-different-register-map)
- [Micronova L023 (DB-9 connector with about 17 V on pin 3)](#micronova-l023-db-9-connector-with-about-17-v-on-pin-3)
- [Wiring checks](#wiring-checks)
- [Troubleshooting](#troubleshooting)
- [Mapping the registers of a new board](#mapping-the-registers-of-a-new-board)

## Summary

|Controller|Stove|Serial connector|Status|
|---|---|---|---|
|N100|Palazzetti Ecofire Violetta 7|-|Reference board of the firmware|
|N100, different register map|Stylefuego (Linea VZ) LVZ 006-09B|DB-9 female|Works with the firmware once its addresses and the `ON` command are changed; room fan speed not found yet|
|I023_6 (hydro, 9 power levels)|Kondor hydro stove, with a replacement board|4-pin CN13|Works with [ESPHome](#using-esphome-with-the-interface-board) and the same interface board|
|L023 (probably)|Canadian Stove Elipse 12C (AMG)|DB-9 female, about 17.5 V on pin 3|Works with the firmware: 5 V buck converter on pin 3, GND and SERIAL swapped, different register map|
|L023_8|Klover Ecompact 270S (boiler)|DB-9, about 16.5 V on pin 3|**Open**: the boiler never answered|

## Using ESPHome with the interface board

The interface board also works with the [ESPHome `micronova` component](https://esphome.io/components/micronova/), as an alternative firmware for the D1 mini. There, every entity has its own memory location and address in the YAML, which helps with boards whose register map differs from the N100 one of this firmware. The bus settings for the interface board are:

```yaml
uart:
  id: micronova_uart
  tx_pin: D4
  rx_pin: D3
  baud_rate: 1200
  data_bits: 8
  stop_bits: 2
  parity: NONE

micronova:
  uart_id: micronova_uart
  enable_rx_pin: D2
```

ESPHome drives `enable_rx_pin` the way the board expects: HIGH while it transmits, LOW (receiver on) the rest of the time.
Its default addresses follow another register map than this firmware (fumes temperature in RAM `0x5A`, flame power in RAM `0x34`, thermostat and power level in EEPROM `0x7D` and `0x7F`, stove switch writing `0x01`/`0x06` to RAM `0x21`): set `memory_location` and `memory_address` for your board.

## Micronova I023 (I023_6, hydro)

The map below was found on a Micronova I023_6 programmed for hydro stoves (9 power levels; the display shows `MICRONOVA VR 16` at boot), fitted on a Kondor hydro stove in place of its original I023, which had 5 power levels. The map belongs to this board and firmware: the original board of the stove, or another I023 firmware, may use other addresses.
The serial port is the 4-pin CN13 connector, wired to the interface board like on the N100 (5V, Serial and GND, see the [README](../README.md#analysis-of-the-pinout)).

It works through the interface board with ESPHome (ESPHome 2026.10.2 and Home Assistant 2026.11). No result has been reported for this firmware on the I023_6: apart from the stove state and the ambient temperature, its registers are not the ones of the N100 map used by the firmware.

### Register map (I023_6)

|Function|Read|Write|Value|Notes|
|---|---|---|---|---|
|Stove state|RAM `0x21`|-|state code|`4` read while working. `7` was read for about 35 s while working (water at 44 °C, setpoint 67 °C), so it is not the N100 standby. The other codes have not been seen|
|On / off|-|RAM `0x21`|`0x01` on, `0x06` off|`[0x80, 0x21, 0x01, 0xA2]`, sent only when the stove is off (state `0`), and `[0x80, 0x21, 0x06, 0xA7]` (6 is the final cleaning in the N100 codes)|
|Ambient temperature|RAM `0x01`|-|0.5 °C steps|°C = value / 2, as on the N100|
|Fumes temperature|RAM `0x02`|-|°C - 30|°C = value + 30: a cold stove reads 0, i.e. 30 °C|
|Water temperature|RAM `0x03`|-|°C||
|Water setpoint|RAM `0x36`|RAM `0x36`|°C, 50-80|e.g. 67 °C: `[0x80, 0x36, 0x43, 0xF9]`|
|Power setting|EEPROM `0x30`|keypad, see below|`0x81`-`0x89`|level 1-9 = value & `0x0F`|
|Current power|RAM `0x37`|-|`0x81`-`0x89`|level shown on the display, value & `0x0F`|
|Flame modulation (?)|RAM `0x34`|-|raw|`0x1B` (27) with the stove off, `0x1E` (30) while working: meaning not clear|
|Keypad: power +|-|RAM `0x58`|`0x50`|`[0x80, 0x58, 0x50, 0x28]`, one power level up|
|Keypad: power -|-|RAM `0x58`|`0x54`|`[0x80, 0x58, 0x54, 0x2C]`, one power level down|

- The power levels have bit 7 set: `0x81` is level 1, `0x89` level 9.
- The power is changed through the virtual keypad register `0x58`, like pressing the keys of the display: the stove then updates the power setting (EEPROM `0x30`) by itself, so there is no direct EEPROM write. On the reference N100 (Palazzetti) the same register holds the power button (`0x5A`), which this firmware sends for `ON`.
- The water setpoint is written in RAM.
- In ESPHome, both `room_temperature` and `water_temperature` divide the value by 2: right for the ambient temperature, while the configuration multiplies the water temperature back by 2.

### ESPHome configuration and dashboard card

- [`esphome/micronova_i023.yaml`](esphome/micronova_i023.yaml): ESPHome configuration for the D1 mini on the interface board, with on/off switch, state, ambient, water and fumes temperatures, power setting and current power, power +/- buttons, water setpoint, plus the number of ignitions and the hours of use counted on the ESP. Put `wifi_ssid`, `wifi_password` and `api_encryption_key` in the ESPHome `secrets.yaml`.
- [`esphome/micronova_i023_card.yaml`](esphome/micronova_i023_card.yaml): Home Assistant dashboard card for those entities (*Edit dashboard > Add card > Manual*).

Every read and write goes through the queue of the `micronova` component (the power buttons use its `custom_button` platform, the water setpoint calls `queue_write_command()`), so a command never collides with a reading. An ignition is counted each time the stove leaves the `Off` state, and the hours of use are the time spent `Working`.
The configuration is derived from the one that runs on the stove: the frames sent to the stove are the same, while the counters and the way the buttons and the setpoint are sent have been reworked. This version compiles with ESPHome 2026.10.2, but it has not run on the stove yet.

## Micronova N100 with a different register map

Stylefuego stove built by Linea VZ, model LVZ 006-09B, with a Micronova N100 and a female DB-9 connector on the back. With the register map of the firmware, `state` and `ambtemp` were right, while `tempset`, `power` and `fan` read `255` and `fumetemp` a meaningless value (5). Dumping RAM and EEPROM gave this map:

|Function|Register|Notes|
|---|---|---|
|Stove state|RAM `0x21`|as in the firmware|
|Ambient temperature|RAM `0x01`|as in the firmware|
|Fumes temperature|RAM `0x5A`|°C (the firmware reads `0x3E`)|
|Flame power (live)|RAM `0x34`||
|Fumes extractor speed|RAM `0x42`|follows the extractor speed shown in the stove status menu, about 300 rpm apart: scaling to be confirmed|
|Power setting|EEPROM `0x7F`|read and write (the firmware uses `0x89`)|
|Target temperature|EEPROM `0x7D`|read and write (the firmware uses `0x8B`)|
|Room fan speed|not found yet|the firmware's `0x8A` reads `255`|
|Switch on|RAM `0x21` = `0x01`|`[0x80, 0x21, 0x01, 0xA2]`: the `ON` of the firmware (`0x5A` in RAM `0x58`) does nothing on this stove|

Apart from the extractor speed, these are the default addresses of the ESPHome `micronova` component, so they are worth a try on any N100 where the firmware reads `255`.
With this firmware they require editing the sketch: `fumesTempAddr = 0x5A`, `powerSetAddr = 0x7F`, `tempSetAddr = 0x7D` and, in `callback()`, `queueCommand(RAM_WRITE, stoveStateAddr, 0x01, "ON")` for the `ON` command.

Open issues:

- The room fan speed register has not been found yet: `fan` keeps reading `255`.
- With an external thermostat in use (a Netatmo), comparing the dumps did not show where the settings were. The map above was found after disabling the external thermostat, and it has not been checked with the thermostat enabled.

## Micronova L023 (DB-9 connector with about 17 V on pin 3)

On the L023 boards found so far, pin 3 of the DB-9 connector carries about 16.5-17.5 V instead of the 5 V of the N100. The Canadian Stove Elipse 12C (AMG) works: its board is probably an L023, according to the specifications found online (the board itself was not inspected). The Klover Ecompact 270S boiler (Micronova L023_8) is still an open issue.

### The supply pin at about 17 V

The interface board powers its receiver (U5 and U6 in the DB9 part of the schematic) from the 5V terminal. With about 17 V there, the LED of the RX optocoupler stays on even when the data line is idle at 5 V, so the board never hears the stove: MQTT shows only `Connected` and every reading fails. This only affects reception: on the Canadian Stove Elipse 12C the `OFF` command worked with pin 3 on the 5V terminal, while the Klover reacted to no command at all.

Fix, which keeps the galvanic isolation between stove and ESP: a 5 V buck converter, with its input on pin 3 and on the GND of the stove, and its output on the 5V terminal of the board (the GND terminal stays on the GND of the stove). This made the Canadian Stove Elipse 12C work.

Alternative, which gives up the isolation: leave pin 3 unconnected, feed the 5V terminal of the board from the 5V (USB) or 3.3V pin of the D1 mini, and connect the GND of the D1 mini to the GND of the stove (pin 8 on the Klover: measure it on your stove). On the Klover the receiver then works as designed: with the DB-9 unplugged, shorting the SERIAL terminal to GND brings D3 low while D2 is low.

### Canadian Stove Elipse 12C: working setup

- **Connector**: female DB-9 with three pins in use, about 17.5 V on pin 3 (the middle pin of the 5-pin row). Seen from the front, the data line (about 5 V at rest) is the second pin from the left of the 4-pin row and GND the third: with the standard numbering of a female connector these are pins 8 and 7, the opposite of the kit plug (pin 7 SERIAL, pin 8 GND). GND and SERIAL had to be swapped with respect to the kit as shipped; the swapped labels of the V1.0 and V1.1 boards (see [Wiring checks](#wiring-checks)) are another possible cause. Measure both pins before wiring.
- **Supply**: 5 V buck converter on pin 3, as above.
- **Registers** that work on this stove:

|Function|Register|Notes|
|---|---|---|
|Stove state|RAM `0x21`|as in the firmware|
|Switch on / off|RAM `0x21` = `0x01` / `0x00`|`[0x80, 0x21, 0x01, 0xA2]` and `[0x80, 0x21, 0x00, 0xA1]` (the `OFF` of the firmware). The `ON` of the firmware (`0x5A` in RAM `0x58`) does nothing|
|Ambient temperature|RAM `0x01`|as in the firmware|
|Fumes temperature|RAM `0x3E`|as in the firmware|
|Power setting|EEPROM `0x7F`|the firmware uses `0x89`|
|Fan speed|EEPROM `0x81`|the firmware uses `0x8A`|
|Target temperature|EEPROM `0x7D`|the firmware uses `0x8B`|

With this firmware: `powerSetAddr = 0x7F`, `fanSetAddr = 0x81`, `tempSetAddr = 0x7D` and, in `callback()`, `queueCommand(RAM_WRITE, stoveStateAddr, 0x01, "ON")` for the `ON` command.

### Klover Ecompact 270S (L023_8): open issue

DB-9 connector of the boiler, measured with the boiler powered and off, against pin 8:

|Pin|Measured|Function|
|---|---|---|
|3|+16.5 V|supply (5 V on the N100)|
|7|4.7 V at rest|serial data|
|8|0 V|GND|
|1, 2, 4, 5, 6, 9|not connected||

With pin 3 on the 5V terminal, the firmware published only `Connected` and `ON`/`OFF` were ignored. With the receiver fed from the D1 mini (alternative above), ESPHome received zero bytes from RAM `0x01`, `0x21`, `0x34`, `0x37`, `0x3B`, `0x3C` and `0x5A`, also with the enable polarity inverted; commands were not tried again with this wiring. Data line measured with a multimeter, with the board connected:

|TX|Receiver (Enable RX)|Data line|
|---|---|---|
|idle|-|4.7 V|
|active|on (D2 LOW)|about 3.0 V|
|active|off (D2 HIGH)|about 1.1 V|

The line never gets close to 0 V: the L023_8 seems to hold it high with a much stronger pull-up than the N100, and with R5 = 510 Ω the LED of the TX optocoupler (U4) gets only about 4 mA from the 3.3 V. When it is on, the receiver also feeds current into the data line through R4, hence the 3.0 V: both this firmware and ESPHome keep it off while transmitting.

Next step, not tested yet: lower R5 to 220 Ω (or add 330 Ω in parallel to it, about 200 Ω in total), for about 10 mA in the LED, still within the limits of the PC817 and of the ESP8266 pin (12 mA). Keep an eye on the temperature of the resistor and of the optocoupler, and check that the low level now gets close to 0 V (with an oscilloscope, if possible).
R5 is the TX resistor in the DB9 part of the schematic (R1 in the RJ11 part): on the V1.2 board it is the vertical resistor next to the En_RX, RX, TX and GND pins of the D1 mini.

## Wiring checks

- **V1.0 and V1.1 boards: the GND and SERIAL labels of the three stove pads (terminal block on V1.1) are swapped.** The connections are the same as on V1.2: the middle pin, next to 5V, is SERIAL, the outer one is GND. V1.2 boards have the right labels.
- Measure the stove connector before wiring it, with the stove powered but off and the board unplugged: find GND (continuity with the chassis or the DB-9 shell), then measure every pin against it. The data line idles at about 5 V. The supply pin is at 5 V on the N100, but at about 17 V on the DB-9 of the L023 (see above): never connect a pin above 5 V to the 5V terminal of the board. The 20 V pin of the N100 4-pin connector is not needed.
- On a female DB-9 (the stove side) seen from the front, the pin numbers are mirrored with respect to a male one (pin 1 is at the right end of the 5-pin row): rely on the numbers molded on the connector. The male plug of the kit uses pin 3 for 5V, pin 7 for SERIAL and pin 8 for GND, and not every stove follows it (see the [Canadian Stove Elipse 12C](#canadian-stove-elipse-12c-working-setup)).
- With GND and SERIAL swapped, the stove neither answers nor reacts to the commands.

## Troubleshooting

|Symptom|Likely cause|What to do|
|---|---|---|
|Only `connection` (`Connected`) is published, no stove value|No valid reply from the stove|Check the wiring (GND and SERIAL) and the voltage of the supply pin: above 5 V, use a [5 V buck converter](#the-supply-pin-at-about-17-v). Then [print the raw replies](#printing-the-raw-replies)|
|`tempset`, `power` and `fan` read `255`|The stove answers, but those EEPROM cells are not used by this board|The settings are elsewhere, e.g. EEPROM `0x7F` (power), `0x7D` (temperature) and `0x81` (fan) on some boards (see above), or map the registers|
|A value makes no sense (e.g. `fumetemp` = 5)|The register is at another address on this board|[Map the registers](#mapping-the-registers-of-a-new-board)|
|`OFF` works, `ON` doesn't|The power button command (`0x5A` in RAM `0x58`) is not supported by this board|Write `0x01` to RAM `0x21` instead (requires editing the sketch, see [above](#micronova-n100-with-a-different-register-map))|
|The values change only after a reboot|The stove is read every 30 minutes (every minute for 30 minutes after a command)|Wait, send a command, or lower `UPDATE_PERIOD` while testing|
|The setup page (192.168.4.1) can't be reached after saving|That address exists only on the `PelletStove-Setup` network|Choose your WiFi network in the portal: the board then gets an address from your router|

### Printing the raw replies

To see what the stove answers, temporarily print each reply in `readRegister()`, just before the checksum check (`if (count < 2 || ...)`):

```cpp
Serial.printf("op=0x%02X addr=0x%02X count=%u", opcode, address, count);
for (uint8_t i = 0; i < count; i++) Serial.printf(" 0x%02X", reply[i]);
Serial.println();
```

Then open the serial monitor at 115200 baud:

- `count=0` on every register: the stove doesn't answer at all. Check the wiring, the connector voltages and the L023 notes above.
- Bytes that fail the checksum: noise on the line, or a reply that is not for the register asked.
- A valid reply with an unexpected value: the register map of the board is different.

## Mapping the registers of a new board

- Reading is safe: read RAM (`0x00`) and EEPROM (`0x20`) from address `0x00` to `0xFF` and compare the dumps taken before and after changing one setting at a time from the stove display (power, temperature, fan), or after switching the stove on and off.
- The keys of the display are writes in RAM `0x58` too (power button `0x5A` on the reference N100, power +/- `0x50`/`0x54` on the I023_6), so a key can be emulated once its code is known.
- Be careful with writes, EEPROM ones above all: they are limited (about 10000), and a wrong value at an unknown address can upset the controller. A controller board was damaged during repeated experiments of this kind.
- When reporting a new board, include the controller model (label on the board, text shown at boot), the stove make and model, the connector with the voltage of each pin, the registers found with their raw values, and what works.
