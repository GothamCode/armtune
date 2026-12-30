# Calibrating a hobby servo arm with a ruler

*Technical report for armtune 0.1. Everything here is simulated. Nothing has been measured on a physical arm. Not peer reviewed.*

## Summary

Low-cost arms use hobby servos that report nothing back, so small assembly errors turn into misses of a centimetre or more. We fit a five-parameter error model with a Gaussian prior to a few ruler measurements of where the arm lands. Over 120 simulated arms, nine measurements cut the average miss at **points that were never measured** from 14.5 mm to **1.45 mm** (95% CI 1.36 to 1.54). The strongest simple alternative, correcting each cell separately and interpolating, reaches 2.40 mm (2.16 to 2.69). The prior is essential: without it the same model fails, because x-y readings cannot tell most of the joint errors apart. The method loses to the simple alternative when servo gain errors are large (8%).

## 1. Problem

An arm with yaw, shoulder, elbow and wrist joints is told to go to joint angles $q$. Forward kinematics $f(q)$ says where the hand should be. A person measures where it really is, with a ruler, in $x$ and $y$. Each measurement takes a person's time, so the aim is to place accurately across the whole table after as few as possible.

## 2. Method

**Error model.** The joints land at

$$\tilde q = q + \delta - e_2\, s\, \frac{r(q+\delta)}{R}$$

where $\delta \in \mathbb{R}^4$ are joint offsets, $s$ is sag, $r$ is horizontal reach, $R$ is full reach and $e_2$ selects the shoulder. The unknowns are $\theta = (\delta, s)$.

**Fit.** With measurements $m_i$ at commands $q_i$, noise $\sigma$ = 3.5 mm and prior $\theta \sim \mathcal N(0, \mathrm{diag}(\tau^2))$, with $\tau$ = 5° for offsets and 4° for sag, we minimise

$$\sum_i \frac{\lVert m_i - f(\tilde q_i;\theta)\rVert^2}{\sigma^2} + \sum_j \frac{\theta_j^2}{\tau_j^2}$$

by Gauss-Newton. The inverse of the final Hessian is used as the posterior covariance $\Sigma$ (a Laplace approximation).

**Command.** To reach a point, solve the inverse kinematics, subtract the learned errors, and only then check servo limits, keeping the hand as close to vertical as those limits allow. The order matters. Checking limits before correcting lets a command be clipped by the servo, which the model cannot see. In early tests that made some fits run away (a wrist offset of 64°), so it is now a regression test.

**Choosing cells.** `ask()` picks the cell that most reduces the trace of the predicted placement covariance over the grid (Bayesian A/V-optimal design [1]).

## 3. Setup

Each simulated arm has offsets with a 3° spread, sag from 1° to 5°, and errors the model does **not** contain: servo gain (2%), link lengths (1 mm), 0.4° servo steps, random play (0.4° per joint per move) and ruler error (1 mm). These values are our estimates for hobby hardware, not measurements.

All methods get the same arm, cells and readings. The score is the average $x$-$y$ miss with random play switched off, on the nine cells and on 16 random points at least 2 cm from any cell. Intervals are 95% bootstrap over arms.

| Method | What it does |
|---|---|
| One average shift | aim off by the mean miss seen so far |
| Correct each cell | aim off by nearby misses, inverse-distance weighted |
| Arm model, no prior | same model, 200° prior |
| **Arm model with prior** | armtune |

## 4. Results

![Main result](img/main.png)

Miss at points never measured, in mm:

| Measurements | 1 | 2 | 3 | 5 | 9 | 18 |
|---|---|---|---|---|---|---|
| Not calibrated | 14.49 | 14.49 | 14.49 | 14.49 | 14.49 | 14.49 |
| One average shift | 7.20 | 5.64 | 5.12 | 4.67 | 4.28 | 4.24 |
| Correct each cell | 7.20 | 4.93 | 4.13 | 3.19 | 2.40 | 2.19 |
| Arm model, no prior | 3.61 | 3.71 | 15.07 | 15.95 | 14.91 | 15.91 |
| **Arm model with prior** | **3.59** | **2.65** | **2.34** | **1.87** | **1.45** | **1.28** |

At nine measurements the paired advantage over correcting each cell is 0.95 mm (0.73 to 1.22), and armtune is better on 86% of arms. Three armtune measurements do about as well as nine for the simple method.

**Why the prior matters.** The sensitivity of all grid placements to $\theta$ has singular values 1.16, 1.09, 0.13, 0.014 and 0.002 cm per degree. Two combinations of errors are clearly visible in $x$-$y$ readings, one is faint, and two are close to invisible. Without a prior the fit chases noise along the invisible ones and sends the arm to impossible poses. With one, it leaves them near zero, which is harmless because they barely move the hand in $x$ and $y$. It also means the learned offsets are **not** a diagnosis of each servo, and that height is left unchecked unless $z$ is measured. Other forms of regularisation, such as a truncated SVD, might work as well. We did not test them.

**Black-box optimization.** `benchmarks/run.py` compares against Gaussian process Bayesian optimization [2] on the same five parameters, scored by one average distance per four placements. It needs 48 placements to reach 4.3 mm on the grid. It is given less information per placement, so this shows the value of the geometry, not a flaw in the optimizer.

**Choosing cells did not help.** In the same benchmark, `ask()` was no better than random cells: 1.8 against 1.7 mm at 8 placements, 1.4 against 1.2 at 48. With nine cells and two dominant error directions, there is little to choose between.

## 5. Stress tests

![Stress tests](img/stress.png)

Sixty arms per setting, nine measurements, new points. One property is changed at a time.

- **Wrong link lengths:** degrades slowly, 1.6 to 2.4 mm at a 1 cm spread. Still ahead, but the gap nearly closes.
- **Large offsets:** at a 10° spread, twice what the prior assumes, 3.3 mm against 14.6 for the simple method.
- **Servo gain:** the weak spot. At 5% the two are level (3.0 and 3.1). **At 8% the simple method is ahead, 4.3 against 5.7.** Gain error should be added to the model.
- **Random play:** hurts every method, since no fixed correction can remove it.

**Is the stated uncertainty honest?** Only roughly. The 90% ellipse holds the true landing point 93% of the time after nine measurements, but 84% after 18, and 42% with 8% gain error. The model does not know it is wrong, so it grows too sure of itself. Treat the number shown by `armtune calibrate` as optimistic.

## 6. Limits

1. **No hardware results.** The simulator was written by the same people as the method and shares its structure. This is the most important gap.
2. One arm geometry and one grid.
3. Height was not scored.
4. Backlash that depends on direction, servo heating and load from the glass are not simulated.

## 7. Related work

Fitting kinematic errors to measured poses is a mature field [3]. Das, Touma and Burdick [4] use Bayesian optimal design to choose measurement poses. armtune claims no new theory. What it offers is a small, tested tool for arms without encoders or external tracking, with the firmware included, and a record of where the approach does and does not pay off.

## Reproduce

```
pip install -e ".[dev]"
python benchmarks/study.py    # sections 4 and 5, about a minute
python benchmarks/run.py      # black-box comparison and cell choice
```

## References

1. K. Chaloner and I. Verdinelli. Bayesian Experimental Design: A Review. *Statistical Science* 10(3), 1995.
2. D. R. Jones, M. Schonlau and W. J. Welch. Efficient Global Optimization of Expensive Black-Box Functions. *Journal of Global Optimization* 13, 1998.
3. B. W. Mooring, Z. S. Roth and M. R. Driels. *Fundamentals of Manipulator Calibration*. Wiley, 1991.
4. E. Das, T. Touma and J. W. Burdick. [Bayesian Optimal Experimental Design for Robot Kinematic Calibration](https://arxiv.org/abs/2409.10802). arXiv:2409.10802, 2024.
