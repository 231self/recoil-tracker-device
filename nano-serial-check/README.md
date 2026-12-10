# Nano 33 BLE Sense Rev2 serial check

The sketch toggles the built-in LED every half-second and prints its state. The Renode bench model covers the nRF52840, the D13 LED, and UART output. Checking Bluetooth, USB serial, or the onboard sensors requires the physical board with this setup.

## Run without the board

Install [Arduino CLI](https://docs.arduino.cc/arduino-cli/installation) and [Renode](https://renode.readthedocs.io/en/latest/introduction/installing.html). On macOS, use `/Applications/Renode.app/Contents/MacOS/renode` if you installed the app in Applications and `renode` is missing from your shell path.

From the workspace root, run the following commands. The Arduino Mbed OS Nano package uses the shared `nano33ble` target for this board.

```sh
arduino-cli core install arduino:mbed_nano
arduino-cli compile --fqbn arduino:mbed_nano:nano33ble \
  --build-property 'compiler.cpp.extra_flags=-DNANO_SERIAL_CHECK_RENODE' \
  --output-dir build/nano-serial-check nano-serial-check
renode --disable-gui --console --plain \
  -e '$firmware=@build/nano-serial-check/nano-serial-check.ino.elf; include @nano-serial-check/check.resc'
```

The Renode log should contain `LED on`, `LED off`, and `LED on` from the emulated UART, with corresponding LED states of `True`, `False`, and `True`.

## Run on the board

Open [the sketch](nano-serial-check.ino) in Arduino IDE with the **Arduino Mbed OS Nano Boards** package. Select **Arduino Nano 33 BLE**, upload over a Micro-B USB data cable, and open the Serial Monitor at 115200 baud. The standard build prints through USB serial.
