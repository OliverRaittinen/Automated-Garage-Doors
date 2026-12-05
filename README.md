# Password RemoteXY dual-door controller

This is the full Uno R4 garage-door firmware. It advertises over BLE as
`GarageDoor-RXY-PW`, keeps the physical OPEN/CLOSE buttons and VM179 RFID
relay operational without a phone, and uses the owner's five-button RemoteXY
interface.

## Build and upload

1. Install ArduinoBLE **2.1.0** and RemoteXY **4.1.11** in Arduino IDE. This
   firmware's peer-boundary queue reset is matched to RemoteXY 4.1.11; review
   and retest the adapter before changing that library version.
2. Copy `remotexy_secrets.example.h` to `remotexy_secrets.h` in this folder.
3. Replace the invalid placeholder with a private password containing 20 to 26
   characters. The real `remotexy_secrets.h` is ignored by Git.
4. Select **Arduino UNO R4 WiFi** and compile the
   `garage_door_dual_remotexy_password_v1_0.ino` sketch.
5. For the first upload and UI test, physically isolate or disconnect actuator
   power while leaving the controller and logic inputs powered.
6. Open Serial Monitor at 115200 baud, then connect to `GarageDoor-RXY-PW`
   from the RemoteXY iPhone app using the private app password.

Connect HC-SR04 **TRIG to D13** and **ECHO to D12**. The Uno R4 WiFi core
captures both echo edges on D12 with an interrupt. Each trigger pulse completes
in one call, and captured echoes retain their measurement time while BLE work
delays the main loop. Test distances with actuator power isolated, first with
the phone disconnected and then with RemoteXY logged in.

## Five-button interface

| RemoteXY button | Behavior |
| --- | --- |
| STOP | Immediately stops both doors and cancels deferred movement; while held, it blocks every local, RFID, and phone start. |
| CLOSE | One press requests normal paired closing. |
| OPEN | One press requests normal paired opening. |
| FORCE CLOSE | Hold continuously for two seconds (2000 ms) to accept force closing. |
| FORCE OPEN | Hold continuously for two seconds (2000 ms) to accept force opening. |

Normal commands keep current protection, closing-only ultrasonic protection,
dead time, and normal timeouts. FORCE OPEN and FORCE CLOSE bypass angles,
current enforcement, ultrasonic enforcement, and automatic timeout. Force
opening retains Door-1-first/2500 ms ordering and force closing retains
Door-2-first/2500 ms ordering. Force opening is stopped only by RemoteXY STOP,
authenticated BLE loss/disconnect, the physical CLOSE button, or the external
power cutoff.

The angle sensors report and confirm CLOSED/OPEN position; they never stop an
actuator. Each actuator runs until its own internal limit switch opens.

## RFID gesture

The first valid VM179 relay tap waits for the configured decision window
(`kRfidDoubleTapWindowMs`, currently 2500 ms). If no second tap arrives, the
single tap selects movement from the angle endpoint states.

| Door 1 | Door 2 | Single-tap movement |
| --- | --- | --- |
| OPEN or MID | CLOSED | Close Door 1 only. |
| OPEN | OPEN | Close both doors. |
| CLOSED | CLOSED | Open both doors. |
| Other combinations | | Use the paired opening behavior. |

A second tap within the decision window requests normal Door-1-only opening.
Competing phone, physical, protection, or active-motion state cancels a pending
tap.

## Physical buttons

Hold OPEN alone to open both doors, or CLOSE alone to close both. Single-button
starts wait 200 ms to allow the second button to join the press.

Hold OPEN and CLOSE together to open Door 1 only. Release either button to stop,
then release both before starting another movement. Pressing both buttons during
another movement stops it and requires both to be released before a new command.

## Security limit

The RemoteXY application password is an access gate, not BLE encryption. The
BLE application traffic is unencrypted and can be sniffed or replayed by a
capable nearby attacker. The firmware does not bond to one iPhone and does not
open automatically on proximity. Use the independent power cutoff whenever
working on the doors.

## Serial diagnostics

At 115200 baud the firmware emits bounded, non-blocking event lines and a
250 ms snapshot containing motors, calibrated angles in tenths of a degree,
both current windows, ultrasonic state, local/RFID inputs, raw BLE state,
password-authenticated state, all five UI inputs, force-hold timing, RFID tap
timing, command counters, loop latency, and the last stop reason. The password
is never printed.

Use [the acceptance guide](../../docs/password-remotexy-full-controller-test.md)
before applying actuator power. If the app shows a stale connection, disconnect
it, wait for the raw BLE disconnect event, reconnect, enter the password again,
and release every UI button once before issuing a new movement command.
