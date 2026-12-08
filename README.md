# Diffy pick

```
firmware/   Arduino Mega, PlatformIO
host/       GUI and MIDI input
```

## New laptop

In PowerShell, install the tools, then close and reopen it so they're on the PATH.

```
winget install --id Git.Git -e
winget install --id Python.Python.3.12 -e
winget install --id ArduinoSA.CLI -e
```

Get the code and everything it needs.

```
git clone https://github.com/strongalex/diffyPickCustom.git
cd diffyPickCustom
python -m pip install -r host/requirements.txt
python -m pip install platformio
arduino-cli core update-index
arduino-cli core install arduino:avr
arduino-cli lib install AccelStepper
```

If `python` isn't found, use `py` in its place. A clone board that shows no COM port in Device Manager needs the CH340 driver.

Flash the boards if they don't already have the current code. Replace COM5 with the Uno's port.

```
cd firmware
python -m platformio run -t upload
cd ..
arduino-cli compile --fqbn arduino:avr:uno firmware/frets
arduino-cli upload -p COM5 --fqbn arduino:avr:uno firmware/frets
```

Run it.

```
cd host
python gui.py
```

`host/calibration.yaml` comes with the clone and holds the strings, heights, pick zero, encoder teach and fret map. Commit it after saving a new calibration.

## Wiring

| Signal | Mega pin |
| --- | --- |
| STEP A, STEP B | D2, D3 |
| DIR A, DIR B | D5, D6 |
| EN | D8 |
| Limit switch | D9 to GND |
| Driver A Tx, Rx | 19, 18 |
| Driver B Tx, Rx | 17, 16 |

## Frets on an ESP32

`firmware/frets_esp32` does the same job as the Uno sketch, with the same commands, so the GUI doesn't change. Its step pulses come from hardware timers, so all six carriages keep full speed together. Power the drivers' VDD rail from the ESP32's 3.3V pin, not 5V.

| Driver | STEP | DIR | Home switch |
| --- | --- | --- | --- |
| 0 | 23 | 22 | 32 |
| 1 | 21 | 19 | 33 |
| 2 | 18 | 5 | 25 |
| 3 | 17 | 16 | 26 |
| 4 | 4 | 2 | 27 |
| 5 | 15 | 13 | 14 |

STEP and DIR alternate down the right header, skipping TX0 and RX0. The switches are six pins in a row on the left header. Driver 5's DIR is the one exception, on 13 on the left.

Each switch goes from its pin to GND. Driver numbers match the Uno, so the carriage map in `config.yaml` and `FLIP` carry over.

```
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32
arduino-cli lib install FastAccelStepper
arduino-cli compile --fqbn esp32:esp32:esp32 firmware/frets_esp32
arduino-cli upload -p COM5 --fqbn esp32:esp32:esp32 firmware/frets_esp32
```

Then set `max_steps` under `frets` in `host/config.yaml` to 20000, so songs plan with the faster carriages.

## SERVO42C

Mode CR_vFOC, MStep 8, En L, Protect Disable, UartBaud 19200, UartAddr e0 on A and e1 on B. Power-cycle after changing UART settings.

## Flash

```
cd firmware
python -m pip install platformio
python -m platformio run -t upload
```

If it times out, unplug the motor supply and retry.

## Run

```
cd host
python -m pip install -r requirements.txt
python gui.py
```

Setup tab, in order. Test UART, Hold, Set pick zero here, Home on switch, set the far end. Teach strings on the Play tab, then Save calibration.

Instead of zeroing the pick by eye, park the carriage where the pick swings clear of the strings and the frame and press Find hard stops. It swings the pick slowly into both stops, zeros it halfway and teaches the encoders. After that every Hold reads the pick angle from the drivers' single turn encoders, even after a power cycle, and every homing checks the belts for a skipped tooth. Teach encoders does the same after a zero by eye. Both need a passing UART test.

## Songs

Tabs in `host/songs` play from the Play tab. Each `Bar` line lists plucks like `4(D)` and strums like `Strum 4-3-2 (2 beats)`, and a header like `[Chorus - x2]` repeats its bars. See `outer_wilds.txt`.

## MIDI

Create a port in [loopMIDI](https://www.tobias-erichsen.de/software/loopmidi.html), send an Ableton MIDI track to it, then pick it on the Play tab and tick Listen. Note mapping is in `host/config.yaml`. Use a negative Track Delay in Ableton to cover travel time.
