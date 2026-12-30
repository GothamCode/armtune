# The original arm

These drawings are from the student-built glassware arm that armtune grew out of. The arm was 3D printed and driven by hobby servos. They are shown for reference: these are images of drawings, not printable files.

**Credit:** the project's report credits the CAD to **Jay Mital**. The title blocks name **Rushil Vyas** as the drafter. Title blocks have been removed from the images here.
**Rights:** the drawings belong to their authors and are **not** covered by this repository's MIT license.

| | |
|---|---|
| ![Arm with stub](arm-with-stub.png) **Arm with stub** (mm) | ![Horn bottom arm](horn-bottom-arm.png) **Horn bottom arm** (mm) |
| ![Base](base.png) **Base** (inches) | ![Ring](mbri-ring.png) **MBRI ring** (mm) |
| ![Servo gear](servo-gear.png) **Servo gear** (inches) | ![Gripper finger](gripper-finger.png) **Gripper finger**, left and right (inches) |
| ![Gripper bottom plate](gripper-bottom-plate.png) **Gripper bottom plate** (inches) | ![Top plate](top-plate.png) **Top plate** (inches) |
| ![Pivot arm](pivot-arm.png) **Pivot arm** (inches) | ![Gripper plate](gripper-plate.png) **Gripper plate** (inches) |

## Measure your own arm

In the "arm with stub" drawing the two pivots are 153.1 - 20 - 20 = **113.1 mm** apart. The original firmware used 121 mm and 102 mm for its two links. We do not know which is right for the arm as built, and armtune's defaults keep the firmware's numbers. Measure pivot to pivot and put your own lengths in `arm.json`. [The report](../report.md#5-stress-tests) shows what wrong lengths cost.
