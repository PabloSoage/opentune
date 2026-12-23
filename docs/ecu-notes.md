# Notes on the two ECUs

Found by reading the calibration and by running the firmware in [tc179x-emu](https://github.com/PabloSoage/tc179x-emu) and
[sh705x-emu](https://github.com/PabloSoage/sh705x-emu). They hold for these two programs; others may differ.

**The lesson that cost the most:** check that a map reaches the output before trusting it. On both ECUs, the map whose name fits best
was not the one in force at full load. Change it, run the firmware and look at the value that is applied.

## Bosch EDC17CP44, program 1248

- **Torque to fuel.** `PhyMod_trq2qBas_MAP` is flat above stock full load (4500 rpm: 470 N·m gives 57.7 mg and 650 N·m gives 59.2).
  Asking for more torque there brings no more fuel. opentune fills that corner with the model's torque, so what the ECU reports
  stays true.
- **Torque axis.** It ends at 650 N·m, internal. Beyond it the ECU reports some 25-30 N·m less than there is.
- **Boost.** Full load reads `PCR_pDesBas03` (0x80303C74). Above it rules the lowest of `PCR_pMaxDesVal`, `PCR_pMaxDesDfl` and
  `PCR_pMaxDesSpd`.
- **Torque limit.** The family in use, by coding, is 0x8038F97C-0x803901D8.
- **Injection timing.** Warm full load reads the map at 0x802B3A4E, not `InjCrv_phiMI1Bas1Temp10_MAP`. Found by bisection in the
  emulator.
- **Injectors.** `InjVlv_tiETPoI10_MAP` ends at 100 mm³. A tune that stretches it injects more than the ECU counts;
  `opentune/injector.py` works out the real quantity.

## Denso SH7059, AX36NCLSW420

- **Injection timing.** What is applied is at FFFF3974: a map plus corrections, held at 20°. There are four maps, blended by coolant
  temperature: `Sys_Var3F120Sf9_MAP` from 20 to 80 °C, `Fn_RpmIq_09D008_MAP` from 85. The corrections add 3° up to 2300 rpm, 2.5 at
  3000 and nothing from 4000. They did not change with fuel, boost, intake temperature or altitude. Which map they come from is
  unknown.
- **Rail.** Four maps too: `Rail_Target3_MAP` from 20 to 78 °C and `Rail_Target4_MAP` from 83, both under `Rail_Limit_MAP`. At 2000 rpm
  and full load that is about 85 or 131 MPa.
- **Boost ceiling.** It is a ratio over the pressure after the air filter. The factory allows up to 2.75.
- **Fuel limits.** Fourth gear is held by the lower of two maps, `Lim_IqGear_u16_MAP` and `Lim_IqGear_f32_MAP`. The second is the
  125 hp version's limit, present in the 110 hp calibration as well.
- **Injectors.** `Inj_Time_MAP` can be stretched like the Bosch one, with the same effect on what the ECU counts.
