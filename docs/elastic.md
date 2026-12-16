# 8817 Elastic station

Run `.\gradlew.bat simulateJava`, connect Elastic 2026.1.2 to localhost, and open `src/main/deploy/elastic-layout.json` through File. Save a copy of your previous layout first. All tabs use the same NetworkTables connection as AdvantageScope. Allow 1200 × 480 pixels plus window chrome. Save a personal copy if customizing.

## Which tab to use

- Drive is the SIM driver screen. With RT held, the cue explains stale vision, positioning, alignment, movement and spin-up. Jam and reverse take priority. Ready is advisory. Manual mode bypasses assisted aiming. Hub off refers to the active window and does not prevent feeding.
- Robot is the hardware view. Check Source first. It groups field position, speed, yaw, Driver Station time (negative means unavailable), battery, CAN and preflight warnings. In SIM the clock follows local practice.
- Auto and Preflight contain the same chooser. Scoring, Swerve, Power + CAN and Vision + nav are for diagnosis.
- Review keeps the last local match. Auto stats keeps the last two-cycle attempt even during the next run. Top counters are per routine since startup, excluding cancellations. On time requires Complete by 20 s. The combined target also requires at least 50 credited fuel. Extra fuel is the increase after the cutoff. Recovery indicates that the routine requested recovery. Last-attempt values include cancellations and may be partial.

## Full match with the Windows FRC Driver Station

1. Disconnect from physical robot networks. On the same PC run WPILib Simulate Robot Code with halsim_ds_socket selected. Open Driver Station and verify communications, robot code and controller 0. Connect Elastic to localhost.
2. In DS Setup set Practice Timing in seconds to Autonomous 20, Delay 3, Teleoperated 110 and End Game 30. Countdown is your choice. The three-second delay lets airborne fuel settle before the winner is chosen.
3. Select the alliance station in DS and choose a SIM routine in Elastic. Select Practice in DS and click Enable. Leave the controller Start button alone. Watch Drive, then Review after the three-second final scoring window.
4. DS modes control the match. Every SIM autonomous enable prepares a new field before Robot schedules the chosen command. A standalone auto also starts this process. Early disable interrupts the match. Within half a second of a period boundary, disable is treated as the expected transition. A gap over six seconds abandons the handoff. A shorter delay starts teleop immediately and shortens the auto scoring window. The sim never enables itself.
5. Hub shifts use R or B game data available at the decision, otherwise simulated auto points versus Match/OpponentAutoFuel (default zero, random ties). Late data does not change an ongoing shift sequence. Station auto stops at disable or 20 s. Use the local rehearsal below for overtime.

## Before a run

1. In Preflight check Source, alliance, driver station, controller 0, gyro, pose freshness, CAN, voltage and chooser. Checks are advisory. The battery warning is below 10 V. CAN warnings include over 85% utilization or any reported errors since boot. Inspect the counters for changes. The CAN tile covers the roboRIO bus only. Swerve exposes each module's drive, turn and absolute encoder connection plus measured currents, angle and wheel speed.
2. Select SIM - Depot + Neutral, the optional 94% pickup variant, or SIM - Trench Double Swipe. The 94% version slows just the collection interval with blended boundaries. Existing autos keep their normal speed. Enable the SIM opponent on Auto before pressing Start to compete for shared fuel. This is a scripted moving disc with a 50-piece inventory and approximate contact impulses. It does not shoot or replace the opponent score input.
3. For a controller-only rehearsal, enable Teleop in simulation and press Start once. Back or Disable aborts. Use Drive while playing. Hub active and shift warnings are separate from mechanical readiness. Automatic release still requires a stationary chassis. The left and right bump/trench targets correspond to the depot-side lanes, mirrored by alliance.
4. Review preserves the last local match, including an interrupted run. The top half reports local match totals. The lower half reports the last two-cycle routine and its per-choice session history. Runs exclude cancellations. Two scores means at least one scored entry in each unload and empty at the end. The 50+ counter uses fuel scored by 20 s. Overtime fuel counts only in practice totals. Travel ignores pose jumps of 0.5 m or more per tick. Restarting the program clears history. Look for the 8817 summary in the console and Review/Result in AdvantageKit.

## Driver controls in simulation

| Input | Action |
| --- | --- |
| Click left stick | Return to scoring position. Hold RT when stopped to track the hub and feed. |
| D-pad up-right / up-left | Approach the trench / bump entry on your alliance side. |
| Move either drive axis or turn, or press RT | Override navigation. |
| D-pad down-right | Toggle automatic collection of nearby simulated floor fuel ahead. Off at startup. |
| LT / RB | Collect manually / reverse. Reverse takes priority. |
| RT / LB + RT | Vision-assisted hub alignment / existing manual mode. A short rumble signals feed readiness on an active hub. |

Existing right-stick modifier and face-button bindings remain available. Simulated floor detection uses field truth and is not real object detection. Vision + nav shows the estimated pose, camera status, latest tag counts and navigation state. Age -1 indicates no accepted pose since reset. The Scoring accuracy figure counts hub entries, including inactive entries. Review uses credited fuel per release. Power + CAN shows voltage history and estimated simulation currents.

## What transfers to hardware

The roboRIO publishes drive and gyro health, estimated pose, supply voltage, CAN status, DS state and the existing auto chooser. This repo configures zero real cameras, two simulated cameras and SIM-only mechanisms. Real preflight therefore flags missing IO. Blank mechanism, camera or match-specific tiles are expected on hardware. The SIM opponent and assists do not command hardware. Voltage limits, readiness, camera calibration and trajectories still need verification on the physical robot.

## Repeat the study

Run the Auto study workflow manually in GitHub Actions. The auto-report artifact contains five CSV files and report.md. Each group runs two routes on both alliances at five pickup factors (90, 94, 100, 102 and 104 percent). Each combination runs once, so use the results as a screening comparison.

- Control uses the normal field.
- Start offsets the chassis up to 10 cm per axis and 4 degrees with matched seeds across pickup factors.
- Vision suppresses fusion at 5.7–7.6 and 15–17 s.
- Battery caps module supply at 9.8 V as a proxy for sag. The logged battery minimum is the separate MapleSim bus measurement.
- Defender moves through neutral fuel, removes captured pieces, and pushes on contact. Contacts and taken fuel are in the CSV.

For a local shard set `$env:AUTO_STUDY = '0'` through `'4'` in PowerShell, run `.\gradlew.bat test --tests "*AutoStudyTest" --rerun-tasks`, then `Remove-Item Env:AUTO_STUDY`. After all five run `python tools/auto_report.py`. Use `python tools/elastic_layout.py --check` to verify layout reproducibility and grid bounds. Running the generator without --check overwrites the repository layout.
