# armtune

**Cheap servo arms miss. armtune fixes most of that with a ruler and about eight measurements.**

Hobby servos have no feedback you can read. Horns go on a few degrees off, the arm sags as it reaches out, and a glass ends up a centimetre or two from where you asked. armtune learns those errors from where the arm really lands, then writes the corrections into the Arduino firmware.

![Average miss against placements measured](docs/benchmark.png)

> **Status:** works in simulation. It has not been run on a physical arm yet. If you try it, [tell us what happened](../../issues/new?template=my-arm.md), good or bad.

## Try it without a robot

```
git clone https://github.com/GothamCode/armtune
cd armtune
pip install -e .
armtune demo
```

## Use it on your arm

1. **Describe the arm.** Copy `examples/arm.json` and put in your own lengths in cm, servo directions and grid.
2. **Check the layout.** `armtune check --arm arm.json` tells you which cells the arm can reach before you build around them.
3. **Upload the firmware** in `firmware/armtune_firmware` (Arduino Uno, PCA9685 servo board, 16x2 LCD, one button). Check the pulse limits for your servos first, and keep a hand on the power switch.
4. **Calibrate.** `armtune calibrate --arm arm.json` gives you servo angles. Send them over serial (`S 90 45 60 80`), measure where the grip centre landed, type it in. Repeat about eight times. Progress is saved after each one.
5. **Upload again** with the `calibration.h` it wrote.

Or from Python:

```python
from armtune import Arm, BayesCalibrator

arm = Arm.load("arm.json")
cal = BayesCalibrator(arm)
cell = cal.ask()                          # where to measure next
q = cal.command(arm.target(cell))         # joint angles to send
cal.tell(q, (0.4, 18.6), cell)            # where it really landed, in cm
```

## How it works

Five numbers describe the arm's errors: an offset for each of the four joints, and a sag that grows with reach. Each starts with a prior ("probably within a few degrees"). Every measurement updates all five at once through the arm's geometry, so one placement teaches it about the whole table. `ask()` picks the cell expected to reduce the remaining uncertainty most.

There is also `BayesOpt`, a small Gaussian process optimizer in plain numpy, for when all you have is a single score per attempt and no model of the arm.

## Benchmark

Average miss in mm across the grid, over 40 simulated arms. The simulator includes errors the model does **not** know about: servo gain, wrong link lengths, servo steps, random play and ruler error. Reproduce it with `python benchmarks/run.py`.

| Placements | 4 | 8 | 16 | 32 | 48 |
|---|---|---|---|---|---|
| Not calibrated | 13.9 | 13.9 | 13.9 | 13.9 | 13.9 |
| Random search, one score | 13.9 | 13.1 | 11.6 | 9.1 | 7.6 |
| Bayesian optimization, one score | 13.7 | 12.9 | 11.5 | 5.5 | 4.3 |
| **Bayesian calibration, random cells** | 2.3 | 1.7 | 1.5 | 1.3 | 1.2 |
| **Bayesian calibration, chosen cells** | 2.1 | 1.8 | 1.6 | 1.5 | 1.4 |

What this says:

- **Using the arm's geometry matters most.** Black-box optimization needs many times more placements and still ends up behind.
- **Choosing cells cleverly does not help here.** On a grid this small, picking at random does just as well. `ask()` is a convenience, not an advantage.
- The comparison is not equal in one way: the calibrator sees x and y for each placement, while the black-box methods see one average distance per four placements.

## Limits

- Four joints (yaw, shoulder, elbow, wrist) and a rigid hand. Elbow-up poses only.
- With x and y only, height is not checked. Type a third number to include it.
- The corrections are fixed. They will not notice a loose screw or a heavier glass.
- Offsets can trade off against each other, so read them as "what makes it land right", not as a diagnosis of each servo.
- Not for people, food, or anything dangerous in the glass.

## Background

This grew out of a student project: a low-cost arm for moving glassware in self-driving labs. Checking that arm's math showed its solver left out the length of the gripper, so it could not reach more than half of its own grid. That is why `armtune check` exists.

Choosing measurements this way for robot calibration has been studied before, for example by [Das, Touma and Burdick (2024)](https://arxiv.org/abs/2409.10802). armtune is an independent, much simpler take aimed at hobby arms.

MIT licensed. See [CONTRIBUTING.md](CONTRIBUTING.md).
