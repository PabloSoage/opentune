# opentune

Finds the full-load curve of a turbo-diesel that gives the most power for the least extra strain on its parts, starting
from the ECU image that is in the car. It then writes that curve into a candidate image and asks the ECU's own firmware,
in an emulator, whether it would really deliver it.

> **Candidates are for study. Nothing here has been flashed, and no result has been on a dyno.** Temperatures, cylinder
> pressure and power come from a model fitted to one car's recordings. Emissions equipment and the factory's protections
> (overspeed, temperature, altitude) are left alone on purpose.

Private for now. No firmware, A2L file or recording is part of this repository: `local.toml` says where they are.

## How it works

1. **Read** (`ecu.py`). Maps in physical units through the A2L, with checksums for Bosch EDC17 (program 1248) and Denso
   SH705x.
2. **Model** (`engine.py`). One cylinder integrated degree by degree (Wiebe, Woschni) and a turbocharger power balance.
   Fast enough for thousands of combinations in under a second.
3. **Fit** (`fit.py`). Volumetric efficiency, wall losses and exhaust heat from the car's recordings and the ECU's own
   fuel-to-torque map. The stock curve is then anchored to the ECU's figures, so the model only has to get *differences*
   right.
4. **Search** (`search.py`). Every combination of fuel, boost, rail and timing at each speed, against eight limits:
   torque, boost, rail, cylinder pressure, exhaust temperature, back pressure, air flow and lambda.
   - *Effort 0*: no part sees more than stock already asks of it somewhere on the curve. Boost, judged speed by speed,
     stays at stock.
   - *Effort 1*: the hard limits of the vehicle profile, taken from the factory's own maps where they exist.
   - The optimum weighs power gained against effort squared. That square is a judgement; `--weight` changes it.
   - *With a goal* (`--target 150 330`, or `--match another-tune.bin`): the least strained way to it, and how much of the
     room between stock and each hard limit it takes. Timing is limited to what the rows of the map can hold.
   - *Squeezed* (`--squeeze`): the most that comes out while each limit is respected (within 3 %) in 95 % of the engines
     tried, and which part holds it back at each speed. Torque is left out of that chance: it is a chosen figure.
5. **Robustness.** The result is run again on 200 engines that differ in what the fit does not pin down.
6. **Write** (`vehicles/*.py`). Through the ECU's own limiters and in its own torque scale, so the gearbox, the stability
   control and the displays are told the truth.
7. **Verify** (`verify.py`). Full load at held speed in [tc179x-emu](https://github.com/PabloSoage/tc179x-emu) or
   [sh705x-emu](https://github.com/PabloSoage/sh705x-emu): which fuel, boost and rail the firmware asks for, and which
   limiter wins. The emulators do not model temperatures, real power or wear.

## Use

Python 3.11 or later, with numpy, scipy and matplotlib.

```
cp local.example.toml local.toml                          # and fill in the paths
python -m opentune.logs trip.csv trip.npz                 # optional: long opendash recordings load faster
python -m opentune cayenne --judge another-tune.bin       # table, work/cayenne/{report.png,result.json,candidate.bin}
python -m opentune.verify cayenne                         # the candidate in the emulator
python -m opentune astra --target 150 330                 # a goal: hp and N·m; results in work/astra/goal
python -m opentune cayenne --match another-tune.bin       # a goal: the torque of another tune, at every speed
python -m opentune astra --squeeze                        # the most without putting a part at risk; work/astra/squeeze
python -m opentune.timing astra/squeeze                   # injection timing and efficiency of its curves
python -m opentune.verify astra/goal
python -m unittest discover tests
```

`--judge` measures somebody else's tune of the same program with the same ruler. `--effort 0..1` skips the optimum.

## Vehicles

| Profile | Engine | ECU |
|---|---|---|
| `cayenne` | Porsche 3.0 V6 TDI | Bosch EDC17CP44, 1248TDFD |
| `astra` | Opel 1.7 CDTI A17DTJ | Denso SH7059, AX36NCLSW420 |

A new one needs a class with the methods of `vehicles/astra_a17dtj.py`: setpoint maps, drag, fit, limits and write.

## What to doubt

- **Exhaust temperature at high speed.** The Cayenne has one hot pull recorded above 3000 rpm.
- **Cylinder pressure.** Never measured; only its change from stock means something.
- **Efficiency.** `opentune.timing` sweeps the start of injection at each speed: best timing, what the curve gives away,
  what a degree costs in cylinder pressure and saves in exhaust heat, CA50, compression pressure and temperature, and where
  the fuel's heat goes. Full load only; "exhaust" is the remainder, so it also takes what the anchoring corrects.
- **Timing** goes up to 6° ahead of stock. Its gain, its cost in cylinder pressure and the extra NOx and noise (not
  modelled) have not been measured on any engine.
- **Factory loads.** On the Astra the parts are the same in the 110 and the 125 hp versions, so "what the factory already
  allows" is the worst of both. The profile, fitted to the 110 alone, gives the 125 its 125 hp and 279 N·m (280 in the book).
- **Coolant.** The Astra blends its rail and timing maps by coolant temperature. Curves are for a warm engine (90 °C); the
  recordings are read with the temperature they had.
- **Other tunes** may stretch the injector opening map, so more fuel comes out than the ECU counts. `injector.py` works out
  the real quantity against the factory map; judging a tune by what its ECU publishes flatters its efficiency.
- **Close to lambda 1** the model gives extra fuel almost no torque. The separate engine model of tc179x-emu gives it nearly
  all, and does not agree that the Cayenne goal equals the tune it matches. Only a dyno settles it.
- Part load is not touched.
