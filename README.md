# Diffy pick

```
firmware/   Arduino Mega, PlatformIO
host/       GUI and MIDI input
```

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

## MIDI

Create a port in [loopMIDI](https://www.tobias-erichsen.de/software/loopmidi.html), send an Ableton MIDI track to it, then pick it on the Play tab and tick Listen. Note mapping is in `host/config.yaml`. Use a negative Track Delay in Ableton to cover travel time.
