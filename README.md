# Robot Arm Dashboard

Control the arm (the left/right differential, the top lift motor, the rotation motor, the wrist servo and the servo claw) from your keyboard.

## Motor sockets

| Motor | Driver socket | Does |
|---|---|---|
| Right (j2) | A2 | pitch / roll, together with the left motor |
| Left (j3) | A1 | pitch / roll, together with the right motor |
| Top (j4) | A3 | lift: vertical rotation, on its own |
| Rotation (j5) | A5 | rotation, on its own |

If a motor turns the wrong way, tick its **Invert** box in the dashboard.

## Run it

1. Plug the arm's Arduino Mega into your computer over USB, and turn on the 12V.
2. Open `dashboard/index.html` in **Chrome** or **Edge** (not Safari or Firefox).
3. Click **Connect USB Serial** and pick the Arduino.
4. Click the page once, then use the keys below.

Only one program can use the Arduino at a time, so close the Arduino Serial Monitor first.

No arm? Click **Start Demo / Simulator** to try it.

## Holo Lab (3D view and point-to-move)

Click **◈ Holo Lab** in the dashboard header (or open `index.html#holo`) for a full-screen holographic 3D view of the
arm. It uses the dashboard's connection, so connect (or start the simulator) in either place. **Esc** or **Exit** goes back.
The jog keys (W/S, A/D, R/F, T/G, Y/H, arrows, Space = stop) still work inside it.

- The cyan arm is where the arm is now (from telemetry). The amber arm is the target.
- Joints, base up: shoulder pitch and roll (the j2/j3 differential), elbow (j4), forearm roll (j5, the motor at the wrist
  end of the forearm that spins the wrist and claw), wrist servo, claw. The base does not rotate (no motor for it in the
  code yet), so sideways reach comes from the shoulder roll.
- **Joint Control:** drag a slider. On release the arm moves there (`G` for the steppers, `GW` wrist, `GC` claw).
- **Target Lock:** click in the view (or type X/Y/Z in mm) to put the claw's grip point there. The glowing grid is the
  floor (the bench top, z = 0, 50 mm squares). Move **Target plane** below 0 to reach under the bench edge.
  To aim in the air (or lower), click a spot, then hold **Shift and drag up/down** (or Shift+scroll): the target rises
  above that spot, the dashed line shows its height over the floor, and the arm moves when you let go.
  Green reticle = reachable, red = not (the reason is shown). The dashed circle is the furthest reach at that height.
- Moves are only sent when the position is trusted (Zero first) and the drivers are on. With nothing connected it's a preview.
- **Calibration:** the lengths come from the CAD renders. Measure the real arm and enter them, and flip a direction (±1)
  if the model turns the opposite way from the real joint. Home is the arm straight up with the wrist at 150°.
  Saved in the browser.
- Anything below the floor turns dim violet, so you can see when the claw is under the bench.
- Needs internet once to load three.js and the fonts.
- Tests: `node tools/test_arm3d_kinematics.js` (maths), and `tools/holo_live_test.js` (26 live scenario and edge tests:
  paste it into the DevTools console of the dashboard, then run `await holoLiveTest()`; it drives the simulator, so
  disconnect the real arm first). `dashboard/holo/dev-model.html` previews the arm model on its own.

## Keys

| Key | Does |
|---|---|
| W / S | Roll left / right |
| A / D | Pitch up / down |
| R / F | Lift up / down (top motor) |
| T / G | Rotate + / − (rotation motor) |
| Y / H | Wrist + / − (wrist servo) |
| → / ← | Claw close / open |
| ↑ / ↓ | Faster / slower |
| Shift | Slow, precise moves (hold) |
| Space | Stop everything |
| E | Motors on / off |
| Z | Set this pose as zero |
| O | Open the claw |

Hold a key to move. Let go to stop.

## Wrist servo wiring

goBILDA 300° servo on the **LIM1** header: signal → **D22**, power and ground the same way as the claw servo
below (its own supply, grounds joined). LIM1 is no longer a limit switch.

## Claw servo wiring

goBILDA 300° Torque servo:
- Signal (yellow/white) → **D11** (J27 IN4)
- Power (red) → a separate **5–7.4 V** supply (it can pull over 2 A, too much for the Arduino)
- Ground (black) → that supply's ground **and** the Arduino's GND

## Board health

The **Board health** panel shows how hard the Arduino is working:
- **5V rail**: should stay near 5 V. Below 4.6 V the board can reset or drop USB (usually the servo or motors pulling it down).
- **CPU load** and **worst pause**: high values mean the motor steps get delayed.
- **Free RAM**.

## Measuring current

The board has no current sensors of its own. Add up to four **INA219** boards (about $3 each).
They're found automatically at power-up.

| Sensor | Address jumpers | Goes in |
|---|---|---|
| 12V total (motors) | none (0x40) | the + wire between the 12V switch and J30 |
| Servo supply | A0 (0x41) | the + wire of the servo's own supply |
| Arduino 5V | A1 (0x44) | optional |
| Spare | A0 + A1 (0x45) | optional |

Each sensor: **VIN+** to the supply side, **VIN−** to the load side, **SDA → D20**, **SCL → D21**,
**VCC → 5V**, **GND → GND**. Every sensor shares the same four SDA/SCL/VCC/GND wires.

**Per-motor current:** both motor drivers share one 12V feed, so one sensor can't watch each motor directly.
With the 12V sensor fitted, click **Current test** in the dashboard. It turns the drivers off, on, then moves
J2, J3 and the claw one at a time, and works out what each one draws.

**Servo current with just the Arduino:** run one jumper from the servo's black wire (at the servo end) to **A0**.
Make sure the Arduino's GND joins the servo supply's ground at the supply. In the dashboard, click **Turn on (A0)**.
The servo's own ground wire works as the measuring resistor. For accurate numbers, grip something,
read a multimeter in series with the servo's red wire, and enter that reading under **Calibrate**.

**No sensor yet?** Measure each A4988's Vref with a multimeter (black on GND, red on the small trim pot).
Enter it in **Estimate from Vref**. Coil current limit = Vref × 1.25 A.

## First time on a new arm

1. Move the arm (including the lift and rotation) to its home pose and press **Z**.
2. Claw limits default to 5° (min) and 180° (max). Change them with **Claw Min / Claw Max** and
   **Apply Claw Limits**.
3. Move the claw to fully open and click **Set open point here**. Then close it as far as it
   should go and click **Set close limit here**. If ← closes it, click **Flip claw direction**.

The arm motors have no position sensors, so the arm counts its steps. If the page says the position
is not verified, do step 1 again. The servo always knows its own position.

## Upload the Arduino code (only once, or after changes)

Open `firmware/ArmDashboard/ArmDashboard.ino` in the Arduino IDE, install the **AccelStepper**
and **Servo** libraries, pick **Arduino Mega 2560** and click Upload.
