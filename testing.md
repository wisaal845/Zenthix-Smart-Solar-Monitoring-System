# Repeatable tests

[Project overview](../README.md) · [Node.js test](../tests/test_model.js) · [Saved output](../tests/check-results.txt)

## Browser model

Run `node tests/test_model.js` from the project root. The test reads the same `web/model.js` file as the workbench, skips the preloaded history and simulates two runs at 85% intensity. Both begin at 0°. Only the automatic run can move.

| Time | Target lamp direction |
| --- | ---: |
| 0 s | 48° |
| 8 s | 70° |
| 12 s | 15° |
| 16 s | 90° |

The model advances every 10 ms and samples power every 250 ms. Each CSV records 41 observations at half-second intervals, including both endpoints. At a target change, the new target appears before the next movement. The CSV omits intermediate power samples, so use the model to reproduce the energy totals.

The first command change occurs at 4.02 s and the first balanced state at 5.72 s. At 20 s the automatic run has accumulated 0.13957 mWh and the fixed run 0.07209 mWh. These rounded results describe this sequence alone. Additional checks cover a shaded panel, meter disconnection and recovery, both travel limits, and the 600-record history limit.

## Bench checks to complete

Make a local copy of the [blank log](bench-log-template.csv) and record the build and test conditions. Keep the original CSVs in `tests/` for the simulation only.

| Check | Procedure | Evidence to save |
| --- | --- | --- |
| Startup and alignment | Start with a stationary lamp and film from the side. | Time until first movement and the direction of the first turn |
| Return to a mark | Move the lamp between two marks and return. Repeat from the other side. | Command, pointer angle and difference for each approach |
| Shade and recovery | Cover both sensors, then restore the same light. | Display state, command and meter readings before, during and after |
| Meter accuracy | Compare panel voltage and load current with reference measurements under stable light. | Units, instruments and discrepancies |
| Communication | Match a local JSON sample to the OLED. Test online logging separately if enabled. | Time, build, values and any verified channel entry |

The simulated results do not measure the motor’s energy consumption. A net energy comparison needs separate measurements of the motor and controller supply over the same interval.

