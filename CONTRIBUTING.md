# Contributing

The most useful contribution is a result from a real arm, good or bad. Open an issue with the "Results from my arm" template.

To work on the code:

```
pip install -e ".[dev]"
pytest
python benchmarks/study.py
python benchmarks/run.py
```

- Any change to the method needs a benchmark run before and after. Paste both tables in the pull request, even if yours lost.
- `arm.py` and `arm_math.h` hold the same math. Change both. The tests compile the firmware version and compare them.
- Keep numpy as the only dependency.

Good places to start: arms with a different number of joints, reading measurements from a phone photo, a sag model that knows how heavy the glass is.
