import numpy as np

from armtune import BayesOpt


def test_finds_the_bottom_of_a_noisy_bowl():
    target, wins = np.array([1.5, -2.0]), []
    for seed in range(5):
        rng, bo = np.random.default_rng(seed), BayesOpt([(-5, 5), (-5, 5)], seed=seed)
        for _ in range(25):
            x = bo.ask()
            bo.tell(x, np.sum((x - target) ** 2) + rng.normal(0, 0.05))
        wins.append(np.linalg.norm(bo.best() - target))
    assert np.median(wins) < 0.6


def test_prediction_matches_data_and_is_unsure_far_away():
    bo = BayesOpt([(0, 1)], seed=0)
    for x in (0.0, 0.1, 0.2, 0.3):
        bo.tell([x], np.sin(5 * x))
    m, s = bo.predict([[0.1], [1.0]])
    assert abs(m[0] - np.sin(0.5)) < 0.1 and s[1] > s[0]


def test_suggestions_stay_in_bounds():
    bo = BayesOpt([(2, 3), (-1, 0)], seed=1)
    for i in range(12):
        x = bo.ask()
        assert 2 <= x[0] <= 3 and -1 <= x[1] <= 0
        bo.tell(x, float(i % 3))
