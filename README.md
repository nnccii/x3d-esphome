# x3d-esphome

ESPHome external component for the Delta Dore **X3D** radio protocol (868.95 MHz, used by Tydom heating
installations) with an RFM69 module. It **listens** to the installation and exposes the room thermostats to
Home Assistant, and can optionally **control** the heating receivers (see [Controller mode](#controller-mode-experimental)):

- **room temperature** of every thermostat, every 5 minutes, 1/100 °C resolution
  (a Tydom box only publishes it to its API every 20 minutes);
- **setpoint** of every zone, whether it is changed on the thermostat, in the Tydom app or through the Tydom API
  (decoded from the Tydom periodic reads, so it is known right after boot);
- **battery low** flag of every thermostat.

By default it is **listen only**: without a `controller:` section the transmit code is not even compiled, so it
cannot disturb the installation.

An optional, **experimental** controller mode can pair RF receivers in a network of its own and read / write their
registers like a Tydom does (see [Controller mode](#controller-mode-experimental)).

The protocol knowledge and the radio settings come from the excellent work of
[mr-sven/x3d-rfm-esp32](https://github.com/mr-sven/x3d-rfm-esp32) (X3D protocol analysis, raw monitor,
controller). This component is a small ESPHome port of the receiving part, plus decoding of what a Tydom
installation sends.

## Hardware

- Seeed **XIAO ESP32-C3** (any ESP32 should work, adapt the pins)
- HopeRF **RFM69HW** or RFM69W, **868 MHz** version (SX1231)
- 10 µF + 100 nF between 3V3 and GND close to the module
- Antenna: a 8.2 cm straight wire (quarter wave) on the ANA pad

![Wiring of the XIAO ESP32-C3 and the RFM69HW](wiring.svg)

| RFM69 | XIAO ESP32-C3 | GPIO |
|-------|---------------|------|
| NSS   | D2            | 4    |
| DIO0  | D3            | 5    |
| SCK   | D8            | 8    |
| MISO  | D7            | 20   |
| MOSI  | D10           | 10   |
| 3.3V  | 3V3           |      |
| GND   | GND           |      |
| RESET | not connected (internal pull-down) | |

**Do not wire MISO to D9 (GPIO9).** GPIO9 is a boot strapping pin of the ESP32-C3: while the ESP32 boots,
NSS is not driven, the RFM69 may consider itself selected and pull MISO low, and the ESP32-C3 then stays in
download mode (flashing works, but the firmware never starts).

## Usage

See [`example.yaml`](example.yaml).

1. Flash it with only `chip`, `frame` and `frames_ok` configured. The `chip` sensor must report RegVersion `0x24`.
2. Identify the devices from the logs or the `frame` text sensor:
   - thermostats send their room temperature every 5 minutes (33-byte frames, header payload `x5 98 08 00`);
     compare the decoded value with the Tydom app to know which room it is;
   - the Tydom box is the device that sends a frame every ~10 seconds (reads of registers `16 11` and `16 41`).
3. Find the `zone` (slot) of each thermostat: change a setpoint from the Tydom app; the Tydom writes register
   `16 31` with a single bit set in the target field: the bit number is the zone.
4. Add the thermostats, `box_id` and `raw_ignore` and flash again.

## Controller mode (experimental)

```yaml
x3d_sniffer:
  id: x3d
  # ...
  controller:
    radio_id: "a1b2c4"       # our own device id, must differ from every X3D device around
    network: 4               # 1-15; network 0 is the one used by a Tydom Home and is refused
    power_dbm: 9             # -2..+13 dBm (RFM69HW PA1+PA2, never the +20 dBm mode)
    max_airtime_per_hour: 3s # 868.7-869.2 MHz allows a 0.1 % duty cycle (3.6 s/h)
    transmit_allowed:
      name: "Transmit allowed"   # switch: nothing is sent while it is off
      # restore_mode: RESTORE_DEFAULT_OFF (default) keeps its last state across reboots, OFF the first time
    result:
      name: "Controller result"  # text sensor with the outcome of the last operation
    backup:
      name: "Controller backup"  # optional: pairings + counter, to replace the board (see below)
    poll_interval: 10min     # optional: grouped read of 16 11 of the zones with a controller_slot (0 = off)
```

A thermostat can also get a Home Assistant **climate** entity (off / heat, setpoint, room temperature):

```yaml
  thermostats:
    - radio_id: "a1b2c3"
      zone: 5              # slot in the Tydom network (to follow its reads and writes)
      controller_slot: 0   # slot in our network, once paired with pair()
      climate:
        name: "Living room heating"
```

Its state comes from the receiver (Tydom reads, thermostat and Tydom writes, our own reads); a change from
Home Assistant is written to the receiver (`16 31`: `<setpoint ×2> 07`, `ff 01` off, `ff 00` on) and shown once
acknowledged. It is refused while transmitting is not allowed.

Methods for `api: actions:` lambdas (see [`example.yaml`](example.yaml)):
`pair()`, `unpair(slot)`, `forget(slot)`, `read_register(slot, reg)`, `write_register(slot, reg, value)`,
`write_setpoint(slot, temperature)`, `set_zone_on(slot, on)`, `poll()` (one read of `16 11` for all zones),
`association_mode(slot)`, `restore(backup)`, `remote_pair()`, `remote_forget(radio_id)`.

- Frames are built exactly like the ones of a Tydom Home (unit-tested byte for byte against captured frames,
  anti-replay counter included). The counter and the paired slots are kept in flash.
- Pairing (as captured from a Tydom Home with an RF 4890): put the receiver in pairing mode (button 3 s), call
  `pair()`. The controller opens pairing (message type `02`, header `85 98 00`, target `ff1f`, first free slot,
  state `e0`), the receiver answers with a token, the controller sends it back with state `e5`.
- `association_mode(slot)` puts an already paired receiver in pairing mode without its button (to pair another
  controller with a receiver out of reach): write of `14 01` = `00 00`, as the "association mode" button of the Tydom
  app. Tested on an RF 4890: its LED blinks, and it still answers our reads afterwards.
- Unpairing sends a reset (action `00`, register `e0 00`) to the slot.
- Removing the receiver from the Tydom app afterwards (Tydom reset of its own slot) keeps our association: the
  receiver still answers our reads.
- Replacing the board without pairing again: the optional `backup:` text sensor (under `controller:`) publishes the
  pairings and the counter, e.g. `007f-12345`, at boot, when the pairings change and every hour. On a new board with
  the same configuration, `restore(backup)` takes them over, with the counter 1000 ahead. Tested on
  the board in service: the receivers accept the jump (the first read after it is acknowledged but empty, the next one
  is normal). Not tested on a real replacement board yet.
- Each message is sent 5 times (pass counter 4 to 0) and answers are collected for 2 to 6 s.
- Safety: one operation at a time, listen before talk (no transmission within 400 ms of a received frame),
  transmit time accounted per rolling hour, refused when the switch is off.

### Thermostat as a remote control (receiver role)

With `remote_climate:`, a Tybox 5101 can be paired with the board instead of its receiver: its buttons then drive a
climate entity (setpoint, off / heat) that an automation can link to anything, an air conditioner for example, and no
relay clicks any more.

```yaml
  thermostats:
    - radio_id: "a1b2c3"
      temperature: { name: "Living room temperature" }   # still received every 5 minutes
      remote_climate:
        name: "Living room Tybox"
```

- Pairing: on the Tybox, `mode` and `+` for 3 s (`rF01`), `−` for 3 s to leave its receiver (`rF00`); call
  `remote_pair()` (open for 2 minutes), then a short `+` (`rF01`). Short press on `mode` and `+` together to leave.
- The board answers as an RF 4890 (3 answers in the time slots after the 5 copies; compared byte for byte with captured
  answers): registers `16 01`, `16 41` and `16 11` read when the thermostat wakes up, writes of `16 31` / `16 41`,
  temperature every 5 minutes. Registers it does not know (`2b 06`, `2b 09`) are passed on without being acknowledged,
  as the real receiver does.
- A change from Home Assistant is only stored: the thermostat reads it the next time it wakes up.
- `remote_forget("a1b2c3")` stops answering. The pairing is in the `backup:` text (`007f-12345,a1b2c3:0`).
- The receiver left alone gets no temperature any more: switch it off, or pair its thermostat again
  (`association_mode(slot)` reopens it if it is paired with the board).
- Tested with two versions of the Tybox 5101 (one reads `16 01`, `16 41`, `16 11` when it wakes up and shows the
  setpoint, the other only reads `16 11` and shows ON); about 25 ms of transmit time per message.
- On the first version, the first press after waking up shows the new value for an instant, then goes back and sends the
  old one: it does the same with its RF 4890.

Use at your own risk: a receiver keeps several associations (thermostat, Tydom, ...), but nothing guarantees that
every receiver model accepts a second controller. Test on a receiver you can reset (RF 4890: button 20 s).

## What has been observed (Tydom Home firmware 03.27.34, Tybox 5101 thermostats, RF 4890 receivers)

- Every thermostat broadcasts its room temperature every **5 minutes**, in the message header
  (`05 98 08 00 <temp LE, 1/100 °C>`). The header flag `0x10` (`15 98`) means battery low.
- The Tydom reads registers `16 11` (setpoint ×2 + status) and `16 41` of all zones every ~10 s
  (target = all zones). The **receivers** answer, each in its slot, not the battery powered thermostats.
- Every 20 minutes the Tydom reads register `15 11` (room temperature) of all receivers, which keep the last value
  broadcast by their thermostat: this is why the Tydom API temperatures are updated only every 20 minutes,
  all at the same second, and can be up to ~25 minutes old.
- A setpoint change from the app or API is written by the Tydom (`16 31`) ~45 ms after the request.
  The data is `<setpoint ×2> 07`.
- Unpairing / pairing from the Tydom app (captured): reset of the slot (action `00`, register `e0 00`), then
  pairing as described in [Controller mode](#controller-mode-experimental); the Tydom keeps pairing open on the
  next free slot for ~15 s, then reads `16 01` of the new receiver (answer `01 01`). The thermostat association is
  not affected. The network byte is `0x80 | network`: the Tydom Home uses network 0.
- Zone off / on: the Tydom writes `16 31` = `ff 01` (off; the receiver then reports `f5` with status flag `0x20`)
  and `ff 00` (back on, the previous setpoint is restored). The thermostat "mode" key does the same, preceded by a
  write of `16 41` = `39 07`. Setpoints are written as `<setpoint ×2> 07`.
- Tested with the controller mode on an RF 4890 already paired with its thermostat and a Tydom: pairing in network 4,
  read of `16 11`, setpoint write and off / on are accepted, and the Tydom keeps controlling the receiver in network 0.
- The anti-replay counter of every device (Tydom, thermostats) increases by one per message, as decoded with
  the algorithm of x3d-lib-2.
- On the thermostat, the first button press only wakes it up (it reads `16 01`, `16 41`, `16 11` of its receiver);
  the new setpoint (`16 31`) is sent after ~2 s without any press.

## License

Apache License 2.0, like [mr-sven/x3d-rfm-esp32](https://github.com/mr-sven/x3d-rfm-esp32) from which the radio
settings are derived.
