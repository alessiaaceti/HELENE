# Insertion campaign — 2026-11-30

## Status

**Campaign incomplete; simulation only.** The run with `sim_sensor:=true` stopped at a harness readiness error while changing sensor stiffness:

```
simulation did not become ready
```

- Rows collected: **125/131**.
- Missing: stiffness block D at **80 and 200 N/mm**, plus 1–2 trials in other categories.
- No controller parameters were changed during the campaign.
- No hardware tests were performed.
- No code commit was made as part of the campaign itself.
- This report records the results communicated on 2026-11-30; raw traces/logs are not included here.

## Results by category

All results below are **end-to-end simulation trials**, not unit-test results.

| Category | Result | Notes |
|---|---:|---|
| A — repeatability | **2 SUCCESS / 10** | Major degradation with realistic sensor enabled. |
| B — misalignment | **17 SUCCESS, 53 FAILURE** | 70 trials reported. |
| B2 — unknown height | **0/9 SUCCESS** | Same outcome as the previous/original campaign. |
| C — delay | **14 SUCCESS / 18** | |
| D — stiffness | **2 SUCCESS / 6 valid** | Only 5 and 20 N/mm were executed; 80 and 200 N/mm are missing. |
| E — injected faults | **5 ABORTED, 6 FAILURE, 1 INVALID** | Four FAILURE cases in APPROACH share a common signature and must be separated from the injected-fault response. |

The category counts above account for 125 recorded trials.

## Main finding: repeatability degrades with the realistic sensor

Category A fell to **2/10 SUCCESS** with `sim_sensor:=true`.

For comparison:
- Original campaign with ideal sensor: **10/10 SUCCESS**.
- Later run without realistic sensor: **7 SUCCESS among 10 valid trials**.
- Realistic sensor campaign: **2/10 SUCCESS**.

The eight A failures were reported as:
- 3 stuck in APPROACH without reaching contact;
- 4 stopped at 1.3–2.0 mm insertion depth;
- 1 timed out in INSERT.

A similar failure pattern appears in C and D.

The realistic sensor configuration includes offset up to approximately **±0.22 N**, drift and approximately **50 mN noise**. Sensitivity of tare/contact detection to these effects is a plausible explanation, but it has **not yet been demonstrated**. A second unresolved hypothesis for the slow/stalled APPROACH cases is concurrent publishing by MoveIt Servo and the insertion node on `/helene/cmd_joint_raw`. Neither hypothesis is confirmed.

## Fault tests and NaN case

The E fault tests were reported as broadly matching their expected outcomes. However, **four FAILURE cases in APPROACH have the same signature** and should not be conflated with the intended injected-fault responses.

The targeted E6 NaN test (NaN lasting 0.5 s) was reproduced in 2/2 trials:
- controller transitioned from INSERT to FAILED about **10 ms after the first NaN sample**;
- descent stopped at approximately **1.05–1.10 mm**;
- peak force was approximately **1.67 N**;
- the previous unsafe behavior (continued descent to roughly −12 mm and approximately 10 N) was not reproduced.

The safety behavior is encouraging, but the campaign classifier expected ABORTED while the controller reports FAILED. End-to-end evidence that the controller remains stopped after the sensor recovers is still missing; that behavior has only been checked in unit tests. The command-zero/gate path was also not fully evidenced in the end-to-end trace.

## Campaign interruption

The campaign did not finish. The harness failed to bring the simulation to the ready state during a stiffness change. This is currently classified as a **harness/execution failure**, not as a controller failure. The D cases at 80 and 200 N/mm were not run.

## Next steps — resume next week

1. **Preserve and inspect raw traces first.** Do not change controller parameters before diagnosing the observed failures.
2. **Diagnose APPROACH stalls.** Correlate force, tare/baseline, contact threshold, tip position, commanded velocity and state transitions. Record publisher identity/timestamps on `/helene/cmd_joint_raw` to determine whether Servo and insertion commands overlap or alternate.
3. **Diagnose insertion stalls at 1.3–2.0 mm.** Reconstruct force, depth, FSM transitions and timeout conditions around the stop.
4. **Test the sensor hypothesis independently.** Compare ideal and realistic sensor inputs while holding controller parameters and command-source configuration fixed; vary one factor at a time.
5. **Repeat invalid trials:** A_rep01 and E1_r1.
6. **Complete stiffness block D:** run 80 and 200 N/mm after fixing or isolating the harness readiness failure.
7. **Close E6 verification gaps:** capture the command-zero publication and gate behavior; keep recording after FAILED to verify no automatic restart when NaN clears.
8. **Re-run category A only after the causes are understood**, to establish whether repeatability has recovered.

## Pause criteria and scope

The project is intentionally **on hold until next week**. No controller parameter tuning, architecture changes, hardware operation, or further long campaign is planned during the pause.

All findings remain simulation-only. They do not establish validation on the physical HELENE robot.
