# Results

Everything here comes from a model fitted to one car of each kind. **Nothing has been flashed and nothing has been on a dyno.**

| | Power | Torque at the crankshaft |
|---|---:|---:|
| Cayenne 3.0 V6 TDI, stock | 257 hp | 586 N·m |
| Cayenne, optimum | 300 hp | 596 N·m |
| Cayenne, squeezed | 301 hp | 620 N·m |
| Astra 1.7 CDTI, stock (A17DTJ) | 112 hp | 259 N·m |
| Astra, the factory's 125 hp version (A17DTR) | 125 hp | 279 N·m |
| Astra, optimum | 135 hp | 292 N·m |
| Astra, squeezed | 146 hp | 330 N·m |
| Astra, goal of 150 hp and 330 N·m | 150 hp | 330 N·m |
| Astra, same goal without touching the timing | 134 hp | 330 N·m |

- **Optimum**: where one more hp starts to cost too much strain.
- **Squeezed**: the most that keeps each limit in 95 % of the engines simulated.
- **Goal**: given figures with the least strain.

## Astra: from 125 to 150 hp

Warm engine, coolant at 90 °C.

| | 110 hp | 125 hp | Goal | Limit used |
|---|---:|---:|---:|---:|
| Exhaust before the turbine, max (°C) | 738 | 851 | 849 | 851 |
| Lowest lambda from 2000 rpm | 1.42 | 1.28 | 1.15 | 1.15 |
| Rail, max (bar) | 1697 | 1763 | 1800 | 1800 |
| Boost, max (kPa absolute) | 242 | 243 | 262 | 265 |
| Cylinder pressure, max (bar) | 169 | 169 | 180 | 186 |

- The 125 hp version has the same parts, so what it asks of them is taken as proven.
- The goal runs no hotter than the 125: more boost and 6-7° more advance at high speed make up for the extra fuel.
- What it does strain is boost, lambda and cylinder pressure. At 4000 rpm cylinder pressure goes from 115 to 160 bar.
- It falls 10 N·m short of the ideal line at 1800 rpm and 9 at 3750.
- With the coolant at 70 °C, cylinder pressure passes its limit by 3 % (192 bar): the cooler timing map is more advanced.
- The ECU starts to cut fuel at 644 °C after the turbine. At sustained full load the model puts even the 125 above that.

### A second opinion

sh705x-emu 0.7.0 has an engine model of its own. 110 hp / 125 hp / goal, held at full load:

| rpm | Torque (N·m) | Before the turbine (°C) | Cylinder pressure (bar) | Lambda |
|---:|---:|---:|---:|---:|
| 2000 | 257 / 269 / 307 | 622 / 641 / 684 | 135 / 137 / 147 | 1.29 / 1.19 / 1.03 |
| 2500 | 259 / 270 / 292 | 635 / 657 / 695 | 136 / 138 / 152 | 1.34 / 1.22 / 0.98 |
| 3000 | 244 / 265 / 285 | 636 / 685 / 682 | 133 / 132 / 157 | 1.42 / 1.18 / 1.12 |
| 3500 | 234 / 251 / 276 | 671 / 701 / 699 | 116 / 122 / 150 | 1.42 / 1.23 / 1.17 |
| 4000 | 209 / 229 / 252 | 693 / 726 / 726 | 104 / 111 / 133 | 1.37 / 1.20 / 1.14 |

It agrees that from 3000 rpm the goal is no hotter than the 125. It does not agree on the rest: about 143 hp and 307 N·m, partly
because less fuel goes in on that bench, and lambda near 1 at 2000-2500 rpm, which means smoke. What decides is how much air really
goes in at 250-260 kPa, and no recording goes beyond stock boost.

## Cayenne

The optimum adds power above 2500 rpm with up to 5 kPa more boost and 2-4° more advance. The exhaust is cooler than stock up to
2750 rpm and hotter above (173 °C more at 4500, still under stock's own highest). The price is cylinder pressure, up to 18 bar more. The turbo's overspeed ceiling and the factory's temperature
protection stay as they are.

A commercial stage 1 of the same program was measured with the same ruler. opentune finds a curve with the same torque from 2000 rpm
on, less fuel and a cooler exhaust. The separate engine model of tc179x-emu disagrees: it gives the commercial tune 5-9 % more torque.
The difference is what an engine makes of extra fuel close to lambda 1, so the tie is not proven.

## Injection timing

From 2000 rpm up, at full load:

| | Cayenne | Astra |
|---|---:|---:|
| Brake efficiency, stock | 33-37 % | 34-39 % |
| Lost by the stock timing against the ideal | 1-6 % | 0-3 % |
| One more degree: torque | +2 to +5 N·m | +0.5 to +1.5 N·m |
| One more degree: cylinder pressure | +5 bar | +4 to +6.5 bar |
| One more degree: exhaust before the turbine | -6 to -11 °C | -8 to -10 °C |
| Compression pressure, no combustion | 92-103 bar | 85-111 bar |

The timing of best efficiency is out of reach because of cylinder pressure, NOx and noise. The first degrees are the ones that pay:
stopping at 99 % of the best saves 4-5° on the Cayenne.

## Quality of the fit

| | Cayenne | Astra |
|---|---:|---:|
| Torque against the ECU's own map (RMS) | 2.2 % | 2.1 % |
| Correction when anchoring to stock | -8.5 to +3.3 % | -3 to -1 % from 2000 rpm; -15 % at 1400 |
| Hot exhaust, median error | -69 °C (37 points) | +7 °C (736 points) |
| Exhaust, 90th percentile of the error | 49 °C | 61 °C |

## Assumptions that weigh the most

- **Cylinder pressure**: 10 % over the factory's highest, on both. Nobody has measured it.
- **Astra**: lambda 1.15, 30 % more back pressure and 25 % more air flow than the factory, compression 18:1, rod length, and a
  friction curve chosen to meet the data sheet, so its stock figures do not validate the model.
- **Torque ceilings**: 620 N·m on the Cayenne and 330 on the Astra are choices, not measurements.
- The rest (boost, rail, exhaust temperature) comes from the factory's own maps or loads.

## What would settle it

Full pulls to the top of the rev range with exhaust temperature recorded, and one dyno session of either car.
