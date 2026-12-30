# armtune

[![tests](https://github.com/GothamCode/armtune/actions/workflows/tests.yml/badge.svg)](https://github.com/GothamCode/armtune/actions/workflows/tests.yml)

**Make a cheap servo arm land where you tell it. All you need is a ruler and nine measurements.**

![The same simulated arm before and after calibration](docs/img/demo.gif)

Hobby servos can't tell you where they really are. Horns go on a few degrees off, the arm sags as it reaches out, and a glass ends up a centimetre or two from where you asked. armtune works out those errors from where the arm actually lands, then writes the corrections into your Arduino firmware. No encoders, no camera, no motion capture.

> **Status: simulation only.** It has not been run on a physical arm yet. Got one? [Your result, good or bad](../../issues/new?template=my-arm.md), is the most useful thing you could add.

## Results

Average miss at points that were **never measured**, over 120 simulated arms:

| Measurements | 1 | 3 | 9 | 18 |
|---|---|---|---|---|
| Not calibrated | 14.5 mm | 14.5 | 14.5 | 14.5 |
| Shift everything by the average miss | 7.2 | 5.1 | 4.3 | 4.2 |
| Correct each cell separately | 7.2 | 4.1 | 2.4 | 2.2 |
| **armtune** | **3.6** | **2.3** | **1.45** | **1.3** |

It beats the best simple method on 86% of arms at nine measurements. It falls behind it when servos have large gain errors (8%). [The full report](docs/report.md) has the method, confidence intervals, stress tests and what didn't work.

## Try it without a robot

```
git clone https://github.com/GothamCode/armtune
cd armtune
pip install -e .
armtune demo
```

## Use it on your arm

1. **Describe the arm.** Copy `examples/arm.json`. Put in your lengths (pivot to pivot, in cm), servo directions and grid.
2. **Check the layout.** `armtune check --arm arm.json` shows which cells the arm can reach, before you build around them.
3. **Upload the firmware** in `firmware/armtune_firmware` (Arduino Uno, PCA9685 servo board, 16x2 LCD, one button). Check the pulse limits for your servos first, and keep a hand on the power switch.
4. **Calibrate.** `armtune calibrate --arm arm.json` gives you servo angles. Send them over serial (`S 90 45 60 80`), measure where the grip centre landed, type it in. Progress is saved after each one.
5. **Upload again** with the `calibration.h` it wrote.

From Python:

```python
from armtune import Arm, BayesCalibrator

arm = Arm.load("arm.json")
cal = BayesCalibrator(arm)
cell = cal.ask()                          # where to measure next
q = cal.command(arm.target(cell))         # joint angles to send
cal.tell(q, (0.4, 18.6), cell)            # where it really landed, in cm
```

## How it works

Five numbers describe the arm's errors: an offset on each joint, and a sag that grows with reach. Each starts with a prior ("probably within a few degrees"). Every measurement updates all five through the arm's geometry, so one placement teaches it about the whole table.

The prior does the heavy lifting. A ruler on the table can't tell most joint errors apart, and without a prior the same model does no better than not calibrating at all.

The package also includes `BayesOpt`, a small Gaussian process optimizer in plain numpy, for when you only have one score per attempt and no model of the arm.

## The arm behind it

<p>
<img src="docs/cad/arm-with-stub.png" width="49%" alt="CAD drawing of the arm with stub">
<img src="docs/cad/servo-gear.png" width="49%" alt="CAD drawing of the servo gear">
</p>

armtune grew out of a student-built arm for moving glassware in self-driving labs. CAD by Jay Mital and Rushil Vyas: [all ten drawings](docs/cad/README.md). Checking that arm's math showed its solver left out the length of the gripper, so by its own numbers it could not reach more than half of its grid. That is why `armtune check` exists.

## Limits

- Four joints (yaw, shoulder, elbow, wrist) and a rigid hand. Elbow-up poses only.
- With x and y only, height is not checked. Type a third number to include it.
- The corrections are fixed. They won't notice a loose screw or a heavier glass.
- The learned offsets make the arm land right. They are not a diagnosis of each servo.
- Not for people, food, or anything dangerous in the glass.

## Contributing

There are [starter issues](../../issues), and real-arm results are especially welcome. See [CONTRIBUTING.md](CONTRIBUTING.md).

The code is MIT licensed. The CAD drawings belong to their authors.
