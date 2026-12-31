# Configuration reference

## Hub: `hoymiles_dtu_rf24:` or `hoymiles_dtu_cmt:`

The hub owns the radio and polls each configured inverter in turn. It is a
standard ESPHome `PollingComponent`, so it accepts the usual `update_interval:`
alongside its own options. Choose the component that matches the radio you
wired up: `hoymiles_dtu_rf24` for HM inverters, `hoymiles_dtu_cmt` for HMS
inverters. An inverter whose serial belongs to the other radio is rejected.
Options common to both:

- `update_interval` (*Optional*, default `15s`): how often each inverter is
  polled for telemetry.
- **`inverters`** (**Required**, list, at least one): the inverters this hub
  talks to. See below.
- `poll_without_time` (*Optional*, boolean, default `false`): poll inverters
  even while the ESP's clock is not set. See below.

Every poll carries the current time, and the inverter sets its own clock from
it. The hub therefore starts polling only once the clock is set, and a config
needs a [`time:`](https://esphome.io/components/time/) platform such as `sntp`
or `homeassistant`; without one it is rejected. Until then the log shows
"clock not set, inverters are not polled". Power limits are sent anyway.

With `poll_without_time: true` no time source is needed, but the inverter is
told the ESP's uptime, a date in 1970, whenever the clock is not set. Its
"yield today" may then be wrong, because it resets with the date.

### `hoymiles_dtu_rf24:` (HM)

- **`ce_pin`** (**Required**, pin schema): radio chip-enable GPIO.
- `irq_pin` (*Optional*, pin schema): radio IRQ GPIO. Must be an internal
  GPIO to get interrupt-driven wakeup; any other pin (or omitting it) falls
  back to polling.
- `pa_level` (*Optional*, one of `min` / `low` / `high` / `max`, default
  `low`): nRF24 PA/LNA transmit power. Standalone (no Ahoy) links have been
  validated on hardware at `max` for a marginal link; raise it if telemetry
  polls are failing to acquire.
- Also accepts the standard SPI device options (`spi_id`, `cs_pin`,
  `data_rate`, `spi_mode`, ...).

### `hoymiles_dtu_cmt:` (HMS)

- **`sclk_pin`**, **`sdio_pin`**, **`csb_pin`**, **`fcsb_pin`**
  (**Required**, pin schemas): the chip's 3-wire SPI lines and its two chip
  selects. All four must be real (internal) GPIOs. With hardware SPI any GPIO
  works, because the signals go through the GPIO matrix.
- `interface` (*Optional*, default `any`): how the 3-wire SPI is driven. Same
  values as the `spi:` component's `interface`:
  - `any`: use a hardware SPI host that no `spi:` bus has claimed. Bit-bang if
    there is none, if a pin is `inverted`, on non-ESP32 targets, or if the host
    fails to initialise at boot.
  - `hardware`: require a free hardware host. Config validation fails if
    there is none, and on non-ESP32 targets (ESP8266, RP2040/RP2350).
  - `spi2` / `spi3` (whichever names the chip has): require that host.
    Validation fails if a `spi:` bus already uses it.
  - `software`: always bit-bang (~330 kHz). On ESP32 this saves 22 to 25 KB of
    flash.

  `dump_config` logs which transport is in use.
- `gpio3_pin` (*Optional*, pin schema): the chip's GPIO3/INT2 "packet
  received" line. Only affects wake-up latency.
- `region` (*Optional*, one of `eu` / `us` / `brazil`, default `eu`): which
  sub-GHz band to configure. This selects the radio's base frequency and the
  legal band, and it also picks the frequency an unbound inverter is expected
  to listen on (868 MHz in the EU, 915 MHz elsewhere).
- `frequency` (*Optional*, frequency, default 865 MHz for `eu`, 918 MHz
  otherwise): the working frequency to poll on, and the frequency inverters are
  told to move to. Must be a multiple of 250 kHz (the chip's channel spacing)
  and inside the region's band. The defaults are what Hoymiles' own DTUs use.
- `tx_power` (*Optional*, -10 to 20, default `13`): transmit power in dBm. The
  default matches the radio's stock configuration; check what your region
  permits before raising it.

There is no `pa_level`, `ce_pin`, `irq_pin` or `spi_id` on this radio.

## `inverters:` (list, under the hub)

- **`id`** (**Required**, ID): used to attach `sensor:`/`text_sensor:`
  entities to this inverter.
- **`serial`** (**Required**, quoted string): the inverter's printed serial
  number, **12 hexadecimal digits** — usually all decimal-looking digits, but
  some models print letters (e.g. HMS prefix `114A`). Quote it
  (`serial: "116182806989"`): unquoted, YAML would read an all-digit serial as
  a decimal number, and the config is rejected. The digits are read as **hex**,
  exactly like Ahoy — they map straight onto the radio address bytes. Parsing
  the serial as a plain decimal number would compute the wrong radio address
  and the inverter would never respond. Just copy the digits off the
  inverter's label. (HMS serials work exactly the same way — the CMT2300A
  carries the address inside the packet instead of in a hardware address
  register, but the derivation is identical.)
  The first four digits select the record layout and must be one of the
  prefixes in the [family tables](../README.md#supported-models). They must
  also belong to the hub's radio: HM and HERF for `hoymiles_dtu_rf24`, HMS for
  `hoymiles_dtu_cmt`.
- `model` (*Optional*, string): the model name to show in the logs, e.g.
  `HM-1200`. Nothing else depends on it. Defaults to the family name, e.g.
  `HM 1000/1200/1500`.

## `sensor:` platform

Keyed by `inverter_id`. All keys are optional — only declare the sensors you
want:

```yaml
sensor:
  - platform: hoymiles_dtu_base
    inverter_id: hm1200
    ac_power: {name: "HM1200 AC Power"}
    ac_voltage: {name: "HM1200 AC Voltage"}
    ac_current: {name: "HM1200 AC Current"}
    ac_frequency: {name: "HM1200 AC Frequency"}
    reactive_power: {name: "HM1200 Reactive Power"}
    power_factor: {name: "HM1200 Power Factor"}
    efficiency: {name: "HM1200 Efficiency"}
    temperature: {name: "HM1200 Temperature"}
    yield_today: {name: "HM1200 Yield Today"}
    yield_total: {name: "HM1200 Yield Total"}
    power_limit: {name: "HM1200 Power Limit"}
    signal_strength: {name: "HM1200 Signal"}   # HMS/CMT2300A only, see below
    channels:
      - number: 1
        dc_voltage: {name: "HM1200 CH1 DC Voltage"}
        dc_current: {name: "HM1200 CH1 DC Current"}
        dc_power: {name: "HM1200 CH1 DC Power"}
        yield_today: {name: "HM1200 CH1 Yield Today"}
        yield_total: {name: "HM1200 CH1 Yield Total"}
        irradiation:
          name: "HM1200 CH1 Irradiation"
          panel_power: 440   # Wp
```

`channels` is a list of per-DC-input entries; `number` (1-4, **Required**)
should cover the inverter model's DC inputs (1, 2 or 4, as OpenDTU defines them
per model). The build warns, without failing, when they don't match:

- a `number` beyond the model's inputs: its sensors only ever publish `NaN`;
- some channels declared but not all of the model's inputs: the missing ones
  are never published. Declaring no channels at all is taken as deliberate and
  does not warn.

Channels may be spread over several `sensor:` entries for the same
`inverter_id` (the `configs/` packages do that); the check looks at all of them
together and reports once per inverter.

`efficiency` is the AC power in percent of the power of all DC inputs, as OpenDTU
calculates it. It is 0 while there is no DC power.

`irradiation` is the power of a DC input in percent of `panel_power` (**Required**,
0-65535), the total rated power in Wp of the panels on that input. With 0 the sensor
is not created. OpenDTU calculates it the same way. It is not a measurement of the sunlight: it is also low while the
inverter limits its power.

`power_limit` is the limit the inverter uses, in percent of its rated power. It is
read after the first good telemetry and then every two minutes. A limit set with
[the number](#number-platform) or [the action](#actions) shows as soon as the inverter accepts it, and is checked four
minutes later: read earlier, it would add an entry to the inverter's event log.

`signal_strength` is the RSSI (dBm) of the last accepted reply. Only the
CMT2300A reports per-packet RSSI, so on an nRF24 (HM) hub the sensor is created
but never publishes. It is the quickest way to judge whether an HMS link has
headroom, or whether a different `frequency:` would do better.

## `text_sensor:` platform

Two independent groups, selected by which ID you key the block on:

```yaml
text_sensor:
  - platform: hoymiles_dtu_base
    inverter_id: hm1200
    status: {name: "HM1200 Status"}       # "offline" / "online"
    last_seen: {name: "HM1200 Last Seen"} # time of the last good telemetry
    last_alarm: {name: "HM1200 Last Alarm"} # Grid: Grid overvoltage
    hardware_model: {name: "HM1200 Hardware Model"}             # HM-1200-4T
    hardware_part_number: {name: "HM1200 Hardware Part Number"} # 269619201
    hardware_version: {name: "HM1200 Hardware Version"}         # 01.00
    firmware_version: {name: "HM1200 Firmware Version"}         # 1.0.12
    firmware_build_date: {name: "HM1200 Firmware Build Date"}   # 2021-10-25 18:37:00
    bootloader_version: {name: "HM1200 Bootloader Version"}     # 0.0.1
    rf_hardware_version: {name: "HM1200 RF Hardware Version"}   # 01.00.00.00
    rf_firmware_version: {name: "HM1200 RF Firmware Version"}   # 01.00.00.00
    grid_profile: {name: "HM1200 Grid Profile"}                 # DE - VDE-AR-N 4105:2018
    grid_profile_version: {name: "HM1200 Grid Profile Version"} # 2.0.0

  - platform: hoymiles_dtu_base
    dtu_id: dtu_rf24
    last_rx_payload: {name: "DTU Last RX Payload"}   # hex dump, diagnostic
    last_radio_error: {name: "DTU Last Radio Error"} # diagnostic
```

The first group requires `inverter_id`; `last_rx_payload`/
`last_radio_error` are hub-level radio diagnostics and require `dtu_id`. At
least one of `inverter_id`/`dtu_id` is required per block. `last_radio_error`
reports why the last power limit failed, and is empty again once one is
accepted.

`status` becomes `offline` after four update intervals without a reply, also
for an inverter that has not answered since the ESP started. `last_seen` is
the UTC time of the last good telemetry (timestamp device class, so Home
Assistant shows how long ago it was). It stays empty while the ESP's clock is
not set, which only happens with `poll_without_time`.

`last_alarm` is the newest alarm in the inverter's event log, with OpenDTU's English
text, or `Unknown alarm` and its number. It stays after the alarm has ended, and is
empty when the log holds no alarm; inverter starts and time calibrations do not
count. The log is read after the first good telemetry, each time the inverter's
event count changes and each time a log client connects (`esphome logs`). Each time,
the whole log, up to 15 events, goes to the ESP's log at level `DEBUG`: first in
hex, then one line per event, inverter starts and time calibrations included:

```text
Alarm log 114400000000: 0001...
  #12 06:41:07-06:41:07 Inverter start
  #13 09:15:22-09:17:40 Grid: Grid overvoltage
  #14 11:02:10-ongoing Grid: Power grid outage
```

An empty log shows `No alarm`. The times are in the timezone of the `time:`
platform. The inverter does not send the date, so an event can be from an earlier
day. See [the protocol notes](hoymiles-protocol.md#alarm-log) for the layout. The
code and texts for it are only in the firmware when an inverter has this sensor.

The `hardware_*`, `firmware_*` and `bootloader_version` values are the device
info OpenDTU shows, in the same format. The inverter is asked for them after
its first good telemetry, once per start of the ESP, so at night they stay
empty until the inverter wakes up. Without an answer they are asked for again
after each poll. `hardware_model` is looked up from the part number. It is
`unknown` for a part number that OpenDTU does not list either, and the log then
shows the number. The time zone of `firmware_build_date` is not known.

`rf_hardware_version` and `rf_firmware_version` are those of the inverter's built-in
radio module, in OpenDTU's format. They are asked for at the same time as the device
info, but only up to five times per start of the ESP, as some inverters may not
answer.

`grid_profile` is the grid code the inverter follows, read at the same time and
named after its standard, or `unknown`. Its voltage and frequency limits, trip
times and other settings are not decoded: the hub logs the whole record in hex, at
level `DEBUG`, when it receives it. With that log level compiled in, it also reads
the profile, with or without these sensors, after the first good poll and after the
next one each time a log client connects (`esphome logs`).
See [the protocol notes](hoymiles-protocol.md#grid-profile) for the layout.

## `binary_sensor:` platform

```yaml
binary_sensor:
  - platform: hoymiles_dtu_base
    inverter_id: hm1200
    producing: {name: "HM1200 Producing"}
```

`producing` is on while the inverter outputs AC power (power device class). It
turns off when the inverter is idle, and when it goes offline.

## `number:` platform

```yaml
number:
  - platform: hoymiles_dtu_base
    inverter_id: hm1200
    power_limit:
      name: "HM1200 Power Limit"
      power_limit_in_watt: true
      rated_power: 1200
```

`power_limit` sets the limit of this inverter at runtime: 0 to 100% of its rated power in
steps of 1%, or 0 W to its rated power in steps of 1 W. Each inverter of a hub can have
one.

- `power_limit_in_watt` (*Optional*, boolean, default `false`): use watts instead of
  percent.

- `rated_power` (**Required** with `power_limit_in_watt: true`, otherwise not used; up to
  6500): the rated AC power of the inverter in W, as on its label. It is the highest value
  of the number. The inverter reports its limit in percent of its rated power, so a wrong
  value shows wrong watts. Once the inverter has reported its hardware model, the log has
  an error if this is not its rated power. A model that is not known is not checked.

- `persistent` (*Optional*, boolean, default `false`): as for
  [the action](#actions), but off by default, because a slider or an automation
  may change the limit often. The inverter then forgets the limit when it
  restarts, which may be every night.

The number shows the limit the inverter uses, whichever way it was set, like the
`power_limit` sensor, which it does not need and which is always in percent: a new value
only shows once the inverter has accepted it. After a start of the ESP it shows 100%, or
the rated power, until the inverter has answered; this is not sent, and the sensor stays
unknown until then. A limit that fails, e.g. because the inverter is off at night, is not
sent again later; `last_radio_error` and the log give the reason.

## `output:` platform

```yaml
output:
  - platform: hoymiles_dtu_base
    inverter_id: hm1200
    power_limit:
      id: hm1200_limit
      min_power: 2%
```

`power_limit` is a [float output](https://esphome.io/components/output/) that sets the
limit of this inverter, for components that drive one, e.g. a PID controller that
avoids feeding into the grid. A level of 0 to 100% is that share of the rated power, in
steps of 0.1%. It takes the options of ESPHome's float outputs. `min_power` is useful
where the inverter should keep running: a limit near 0% may stop it.

The limit is never persistent. Every level written is sent, and a newer one replaces
one that still waits for the radio. Limits alternate with polls, so writing more than
about once a second only keeps the radio busy.

## Actions

**`hoymiles_dtu_base.set_power_limit`** — sets the inverter's active-power
limit via the DevControl protocol path. Non-blocking: it queues onto the same
request state machine telemetry polling uses, so calling it never stalls the
ESPHome loop, and it's automatically deferred if a telemetry exchange is
already in flight.

- `id` (**Required**): the hub to target (either radio).
- `percent` (*Optional*, 0-100, default `100`, templatable): relative power
  limit.
- `persistent` (*Optional*, boolean, default `true`, templatable): `true`
  survives an inverter restart/grid dropout; `false` reverts on the next
  power cycle.

```yaml
button:
  - platform: template
    name: "Limit to 80%"
    on_press:
      - hoymiles_dtu_base.set_power_limit:
          id: dtu_rf24
          percent: 80
          persistent: false
```

The action only reaches the first inverter configured on the hub. For any other one,
use its [`power_limit` number](#number-platform), which automations can set with
`number.set`.
