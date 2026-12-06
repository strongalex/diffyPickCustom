# Diffy pick

```
firmware/   Arduino Mega, PlatformIO
host/       GUI and MIDI input
```

## New laptop

1. Install [Git](https://git-scm.com/download/win), [Python 3.10 or newer](https://www.python.org/downloads/) with "Add python.exe to PATH" ticked, and the [Arduino IDE](https://www.arduino.cc/en/software).
2. Get the code and the Python packages.

   ```
   git clone https://github.com/strongalex/diffyPickCustom.git
   cd diffyPickCustom/host
   python -m pip install -r requirements.txt
   python -m pip install platformio
   ```

3. `host/calibration.yaml` comes with the clone. It holds the strings, heights, pick zero, encoder teach and fret map, so commit it after saving a new calibration.
4. In the Arduino IDE, open Library Manager and install AccelStepper. The fret Uno's sketch needs it.
5. Plug in the Mega and the Uno. Each shows up as a COM port in Device Manager. A clone board with no port needs the CH340 driver.
6. Flashing is only needed if the boards don't already have the current code. See Flash below for the Mega, and open `firmware/frets/frets.ino` in the Arduino IDE to upload to the Uno.
7. Run `python gui.py` from `host`. Pick the Mega's port at the top and connect, then pick the Uno's port next to Frets and connect.

## Wiring

| Signal | Mega pin |
| --- | --- |
| STEP A, STEP B | D2, D3 |
| DIR A, DIR B | D5, D6 |
| EN | D8 |
| Limit switch | D9 to GND |
| Driver A Tx, Rx | 19, 18 |
| Driver B Tx, Rx | 17, 16 |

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
