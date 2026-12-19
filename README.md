# sensors

Logs room climate and air quality on a Linux machine and serves the history
as a web page. Everything runs as an ordinary user: Bluetooth goes through
bluetoothd over D-Bus, with passive scanning.

![](screenshot.png)

## Sensors

- **SensorPush HT1 and HT.w** (temperature, humidity): `ht1scan` logs their
  broadcasts; `ht1fill` recovers gaps from the history stored in the
  sensors and reads their battery voltages. After a battery change a sensor
  stays silent until it is activated; the `ht1watch` service notices and does
  that within minutes. `ht1fill -A <address>` activates a new HT.w.
- **SwitchBot Meter Pro CO2** (temperature, humidity, CO2): `swbscan`.
- **Sensirion SPS30** (particulate matter) on a USB serial board: `sps30log`.
- `sensorweb` serves the page (port 8080): a card per name, ranges from 3
  hours to everything.

## Build and run

Needs a C compiler and `libsystemd-dev`; bluetoothd needs
`Experimental = true` in `/etc/bluetooth/main.conf`.

    make                 # also creates data/
    cp systemd/* ~/.config/systemd/user/
    systemctl --user daemon-reload
    systemctl --user enable --now ht1scan swbscan sps30log sensorweb ht1watch ht1fill.timer

The units expect the project in `~/projects/sensors`. For the services to
run without a login session: `loginctl enable-linger <user>`. `sps30log`
needs the user in the `dialout` group.

## License

GPL-3.0-only; see `LICENSE`. The sensor protocols were worked out from the
SensorPush Bluetooth API page, from the MIT-licensed projects
sensorpush-ble, pySwitchbot and ha-sensorpush-ht1, and from Bluetooth
captures; no code was copied from them.
