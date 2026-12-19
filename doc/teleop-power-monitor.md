# TeleOp power logging

1. Set `ENABLE_POWER_LOGGING = true` in `RobotTeleop.java`, then deploy TeamCode and run **RobotTeleop**. The Driver Station shows the recording filename. Set the flag back to `false` for normal driving.
2. Stop the OpMode to finish the CSV. With ADB connected to the Robot Controller, copy the recordings to your computer:

   ```sh
   adb pull /sdcard/FIRST/data/power-logs .
   ```

3. Open [teleop-power-viewer.html](teleop-power-viewer.html) in a browser and choose the CSV. The viewer runs offline. Move the pointer over a plot to read a sample.

For a diagnostic run, record a few seconds of idle baseline. Then drive, spin up the shooter, feed, turn the turret, and exercise the gate and flower individually. Leave a short pause between actions so spikes are easier to match to the mechanism. Compare the motor current with its command and the Hub input voltage. A sustained rise in current at the same command is worth comparing against a repeat run under a lighter load.

| Trace | What it measures |
| --- | --- |
| Total input watts | The sum of input volts × input amps from Hub addresses 173 and 5. Measure any separately powered equipment at the battery with an inline meter if you need the full robot draw. |
| Motor current | REV motor-channel current for the four drive motors, intake, turret, and shooter. The viewer shares an axis scale across the seven motor plots. |
| Motor watts estimate | Current × absolute SDK command × hub input voltage. In encoder velocity modes the SDK command can be a speed target, so the estimate may differ substantially from electrical power. Use an inline meter for actual per-device watts. |
| Servo rail current and estimated power | One current reading per Hub. The Control Hub rail corresponds to the gate and the Expansion Hub rail to the flower as long as those are the only devices attached to their respective servo banks. The viewer estimates rail watts using 5 V nominal. It also plots the gate position command and the flower arm home switch, with 1 for pressed. Older recordings show the flower position command. |

The logger takes up to five samples per second on the OpMode thread. Very brief peaks can fall between samples. The read-time plot shows how long the extra hardware queries took. Empty CSV fields mean a device or reading was unavailable. REV SDK current calls can also return zero on communication failure, so check the Robot Controller log if a powered device unexpectedly reads zero.
