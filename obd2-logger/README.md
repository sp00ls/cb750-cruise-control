# Hornet OBD-II logger

This ESP32 firmware polls the Honda Hornet for speed and engine RPM over OBD-II every 500 ms and prints both readings to the serial monitor.

![Breadboard wiring diagram](schematic.png)

## Build and run

With ESP-IDF 5.4.x installed, connect the ESP32 over USB. From the repository root on macOS, run

```sh
cd obd2-logger
. tools/clion-env.sh
idf.py build
ls /dev/cu.*
idf.py -p /dev/cu.usbserial-XXXX flash monitor
```

Replace `/dev/cu.usbserial-XXXX` with the ESP32 port listed by `ls`. Press `Ctrl+]` to exit the monitor.
