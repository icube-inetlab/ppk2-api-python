"""ADC conversion and spike filtering: the frozen measurement core.

Two kinds of expectation live here.

* Structural cases use a calibration chosen so the arithmetic is exact in binary
  floating point (see ``helpers.IDENTITY_MODIFIERS`` and the alpha values in
  ``helpers.decode_device``). Every expected value is then a literal that can be
  checked by hand, not a restatement of the formula.
* ``TestFrozenArithmetic`` pins the real conversion with the device's default
  calibration. Those literals are reference values: if they change, the measured
  current changed, which the parent project's ADR 0003 forbids. Do not update
  them to make the suite pass.
"""

import pytest

from helpers import DEFAULT_MODIFIERS, PER_RANGE_MODIFIERS, decode_device


@pytest.fixture
def device():
    return decode_device()


class TestCalibrationFormula:
    def test_applies_every_calibration_term(self):
        # O=100, R=2, GS=0.5, GI=3, S=2, I=7, UG=2, adc_mult=4, vdd=2000 mV:
        #   result_without_gain = (200 - 100) * (4 / 2)            = 200
        #   gain stage          = 200 * (0.5 * 200 + 3)            = 20600
        #   offset stage        = 2 * (2000 / 1000) + 7            = 11
        #   adc                 = 2 * (20600 + 11)                 = 41222
        terms = {"O": 100.0, "R": 2.0, "GS": 0.5, "GI": 3.0,
                 "S": 2.0, "I": 7.0, "UG": 2.0}
        device = decode_device(
            modifiers={key: {str(i): value for i in range(5)}
                       for key, value in terms.items()},
            current_vdd=2000,
            adc_mult=4.0,
        )

        assert device.get_adc_result(0, 200) == 41222.0

    def test_uses_the_calibration_of_the_requested_range(self):
        # Only R differs between ranges: range n divides by (n + 1).
        results = [
            decode_device(modifiers=PER_RANGE_MODIFIERS,
                          adc_mult=1.0).get_adc_result(rng, 120)
            for rng in range(5)
        ]

        assert results == [120.0, 60.0, 40.0, 30.0, 24.0]

    def test_source_voltage_enters_through_the_s_term(self):
        terms = {"O": 0.0, "R": 1.0, "GS": 0.0, "GI": 0.0,
                 "S": 3.0, "I": 0.0, "UG": 1.0}
        modifiers = {key: {str(i): value for i in range(5)}
                     for key, value in terms.items()}

        # adc = 1 * (0 + (3 * vdd/1000 + 0)); the mV -> V conversion is /1000.
        at_2000 = decode_device(modifiers=modifiers, current_vdd=2000, adc_mult=1.0)
        at_1000 = decode_device(modifiers=modifiers, current_vdd=1000, adc_mult=1.0)

        assert at_2000.get_adc_result(0, 500) == 6.0
        assert at_1000.get_adc_result(0, 500) == 3.0

    def test_negative_current_is_returned_as_is(self, device):
        # An offset larger than the reading is a genuine negative current; it
        # must not be clamped away.
        device.modifiers["O"] = {str(i): 300.0 for i in range(5)}

        assert device.get_adc_result(0, 100) == -200.0


class TestSpikeFilter:
    """The rolling averages only replace the raw value around a range switch."""

    def test_steady_range_returns_the_unfiltered_value(self, device):
        # alpha = 0.5 / alpha5 = 0.25 (helpers.decode_device).
        results = [device.get_adc_result(0, 100), device.get_adc_result(0, 200)]

        assert results == [100.0, 200.0]
        # The averages are still maintained for the next switch.
        assert device.rolling_avg == 150.0
        assert device.rolling_avg4 == 125.0

    def test_range_switch_returns_the_fast_average_for_three_samples(self, device):
        #   100 -> first sample, filter primed, raw value
        #   200 -> switch to range 1: rolling_avg = .5*200 + .5*100  = 150
        #   300 -> still filtering:   rolling_avg = .5*300 + .5*150  = 225
        #   400 -> last filtered:     rolling_avg = .5*400 + .5*225  = 312.5
        #   500 -> filter expired, raw value again
        results = [device.get_adc_result(rng, value) for rng, value in
                   [(0, 100), (1, 200), (1, 300), (1, 400), (1, 500)]]

        assert results == [100.0, 150.0, 225.0, 312.5, 500.0]
        assert device.after_spike == 0
        assert device.prev_range == 1

    def test_switch_into_range_4_uses_the_slow_average_and_holds_it_back(self, device):
        #   100 -> raw
        #   200 -> switch to range 4, first sample: both averages are rolled
        #          back to their previous value, so rolling_avg4 stays 100
        #   300 -> second sample, still consecutive < 2: rolled back again
        #   400 -> third sample: no rollback, rolling_avg4 = .25*400 + .75*100
        #   500 -> filter expired, raw value again
        results = [device.get_adc_result(rng, value) for rng, value in
                   [(0, 100), (4, 200), (4, 300), (4, 400), (4, 500)]]

        assert results == [100.0, 100.0, 100.0, 175.0, 500.0]

    def test_range_4_is_matched_as_an_integer(self, device):
        # The modifier lookup no longer stringifies the range, so the "== 4"
        # comparison must see the int the caller passes. Range 3 takes the fast
        # average, range 4 the slow one, on the very same sample sequence.
        fast = decode_device()
        slow = decode_device()

        fast.get_adc_result(0, 100)
        slow.get_adc_result(0, 100)

        assert fast.get_adc_result(3, 200) == 150.0   # rolling_avg
        assert slow.get_adc_result(4, 200) == 100.0   # rolling_avg4, rolled back

    def test_filter_restarts_on_every_new_switch(self, device):
        device.get_adc_result(0, 100)
        device.get_adc_result(1, 200)      # switch: 3 filtered samples
        device.get_adc_result(1, 300)
        device.get_adc_result(1, 400)
        assert device.after_spike == 0

        # A second switch must re-arm the counter, not stay expired.
        device.get_adc_result(2, 500)
        assert device.after_spike == 2
        assert device.consecutive_range_samples == 0

    def test_first_sample_primes_both_averages(self, device):
        assert device.rolling_avg is None
        assert device.rolling_avg4 is None
        assert device.prev_range is None

        assert device.get_adc_result(2, 640) == 640.0

        assert device.rolling_avg == 640.0
        assert device.rolling_avg4 == 640.0
        assert device.prev_range == 2


class TestFrozenArithmetic:
    """Reference values for the default calibration. See the module docstring."""

    @pytest.fixture
    def device(self):
        return decode_device(modifiers=DEFAULT_MODIFIERS, current_vdd=3300,
                             adc_mult=1.8 / 163840)

    def test_adc_multiplier(self, device):
        assert device.adc_mult == 1.0986328125e-05

    @pytest.mark.parametrize(
        "measurement_range, expected",
        [
            (0, 0.0004261567224637384),
            (1, 0.0043418885202154865),
            (2, 0.04517040712293203),
            (3, 0.6860626828567967),
            (4, 114.66497211858609),
        ],
    )
    def test_current_for_a_mid_scale_reading(self, measurement_range, expected):
        device = decode_device(modifiers=DEFAULT_MODIFIERS, current_vdd=3300,
                               adc_mult=1.8 / 163840)

        # Exact equality on purpose: the measurement core is frozen, so even the
        # last bit of the result is part of the contract.
        assert device.get_adc_result(measurement_range, 40000) == expected

    def test_zero_reading_is_zero_current(self, device):
        assert device.get_adc_result(0, 0) == 0.0
