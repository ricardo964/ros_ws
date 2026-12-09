import math

import pytest

from sensores.filters import ExponentialLowPass, MedianFilter


def test_low_pass_first_sample_initializes():
    low_pass = ExponentialLowPass(0.3)
    assert low_pass.update(10.0) == 10.0


def test_low_pass_step():
    low_pass = ExponentialLowPass(0.5)
    low_pass.update(0.0)
    assert low_pass.update(10.0) == pytest.approx(5.0)
    assert low_pass.update(10.0) == pytest.approx(7.5)


def test_low_pass_alpha_one_is_passthrough():
    low_pass = ExponentialLowPass(1.0)
    low_pass.update(3.0)
    assert low_pass.update(-2.0) == -2.0


def test_low_pass_rejects_bad_alpha():
    with pytest.raises(ValueError):
        ExponentialLowPass(0.0)


def test_median_rejects_spike():
    median = MedianFilter(5)
    for sample in (0.20, 0.21, 1.02, 0.19, 0.20):
        output = median.update(sample)
    assert output == pytest.approx(0.20)


def test_median_window_slides():
    median = MedianFilter(3)
    for sample in (1.0, 2.0, 3.0, 10.0, 11.0):
        output = median.update(sample)
    assert output == 10.0


def test_median_handles_no_echo():
    median = MedianFilter(3)
    median.update(0.5)
    median.update(math.inf)
    assert median.update(0.6) == pytest.approx(0.6)
