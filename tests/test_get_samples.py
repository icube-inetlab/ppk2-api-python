"""Buffer decoding: ``_handle_raw_data`` and ``get_samples``.

``get_samples`` is called on every serial read, and a serial read does not
respect the 4-byte sample boundary. The carry-over through ``self.remainder`` is
therefore the part that has to hold: a desync there shifts every subsequent
sample and every digital bit of the acquisition.

The identity calibration of ``helpers.decode_device`` makes an expected sample
exactly ``adc_field * 4 * 1e6`` (the ADC field is multiplied by 4 before the
conversion, and the result is converted from A to uA).
"""

import pytest

from helpers import PER_RANGE_MODIFIERS, decode_device, raw_stream, raw_word


@pytest.fixture
def device():
    return decode_device()


# Five readings, one per digital pattern, all in measurement range 0 so the
# spike filter never engages and each sample decodes independently.
WORDS = [raw_word(adc_field=field, measurement_range=0, digital_bits=field)
         for field in (1, 2, 3, 4, 5)]
STREAM = raw_stream(WORDS)
EXPECTED_SAMPLES = [4_000_000.0, 8_000_000.0, 12_000_000.0, 16_000_000.0, 20_000_000.0]
EXPECTED_DIGITAL = [1, 2, 3, 4, 5]


class TestHandleRawData:
    def test_decodes_current_and_digital_bits_of_one_reading(self, device):
        word = raw_word(adc_field=1000, measurement_range=2, digital_bits=0b10101010)

        # ADC field 1000 -> 1000 * 4 = 4000 (identity calibration) -> uA.
        assert device._handle_raw_data(word, device._decode_context()) == (
            4_000_000_000.0, 0b10101010)

    @pytest.mark.parametrize(
        "measurement_range, expected",
        [
            (3, 50_000_000.0),      # 50 * 4 / R3 (= 4), in uA
            (4, 40_000_000.0),      # 50 * 4 / R4 (= 5)
            # The field is 3 bits wide (0-7) but only 5 ranges are calibrated:
            # an out-of-range value must read as range 4, not as range 3 and not
            # as an IndexError (which would silently drop the sample).
            (5, 40_000_000.0),
            (7, 40_000_000.0),
        ],
    )
    def test_measurement_range_is_clamped_to_the_highest_calibrated_one(
            self, measurement_range, expected):
        # R is the range index + 1 here, so a lookup in the wrong range shows up
        # in the decoded current.
        device = decode_device(modifiers=PER_RANGE_MODIFIERS)
        word = raw_word(adc_field=50, measurement_range=measurement_range,
                        digital_bits=0)

        assert device._handle_raw_data(word, device._decode_context()) == (expected, 0)

    def test_undecodable_reading_is_reported_as_a_hole(self, device):
        # A calibration the range cannot be looked up in: the sample must be
        # dropped, not raised through the acquisition loop.
        broken_context = (16383, 0, 114688, 14, -16777216, 24, [])

        assert device._handle_raw_data(WORDS[0], broken_context) == (None, None)


class TestGetSamples:
    def test_decodes_every_whole_sample_of_a_buffer(self, device):
        samples, digital = device.get_samples(STREAM)

        assert samples == EXPECTED_SAMPLES
        assert digital == EXPECTED_DIGITAL
        assert device.remainder == {"sequence": b"", "len": 0}

    def test_trailing_partial_sample_is_kept_for_the_next_read(self, device):
        samples, digital = device.get_samples(STREAM[:14])   # 3 samples + 2 bytes

        assert samples == EXPECTED_SAMPLES[:3]
        assert digital == EXPECTED_DIGITAL[:3]
        assert device.remainder == {"sequence": STREAM[12:14], "len": 2}

    @pytest.mark.parametrize("split", [4, 5, 6, 7, 8, 9, 10, 11, 12, 16])
    def test_a_sample_split_across_two_reads_is_decoded_once_and_intact(
            self, device, split):
        first_samples, first_digital = device.get_samples(STREAM[:split])
        second_samples, second_digital = device.get_samples(STREAM[split:])

        # Whatever the boundary, the acquisition sees the same stream: no
        # duplicated, dropped or corrupted sample.
        assert first_samples + second_samples == EXPECTED_SAMPLES
        assert first_digital + second_digital == EXPECTED_DIGITAL
        assert device.remainder == {"sequence": b"", "len": 0}

    def test_reads_are_stateful_across_three_buffers(self, device):
        # 4-byte reads that never align with the sample boundary after the first.
        chunks = [STREAM[0:6], STREAM[6:9], STREAM[9:20]]
        samples = []
        digital = []
        for chunk in chunks:
            chunk_samples, chunk_digital = device.get_samples(chunk)
            samples += chunk_samples
            digital += chunk_digital

        assert samples == EXPECTED_SAMPLES
        assert digital == EXPECTED_DIGITAL

    def test_digital_bits_stay_aligned_with_their_sample(self, device):
        # Bit 0 (PPS) rises on the third reading only; the timestamp channel is
        # silent. A desync would move the rising edge onto another sample.
        words = [raw_word(adc_field=f, measurement_range=0, digital_bits=bits)
                 for f, bits in [(10, 0), (20, 0), (30, 1), (40, 0)]]
        samples, digital = device.get_samples(raw_stream(words))
        channels = device.digital_channels(digital)

        assert samples == [40_000_000.0, 80_000_000.0, 120_000_000.0, 160_000_000.0]
        assert channels == [[0, 0, 1, 0], [0, 0, 0, 0]]

    def test_spike_filter_state_carries_across_buffers(self, device):
        # The filter must not restart at each serial read: a range switch on the
        # last sample of a buffer keeps filtering into the next one.
        first = raw_stream([raw_word(100, 0, 0), raw_word(200, 1, 0)])
        second = raw_stream([raw_word(300, 1, 0)])

        first_samples, _ = device.get_samples(first)
        second_samples, _ = device.get_samples(second)

        # 400 raw, then the switch: rolling_avg = .5*800 + .5*400 = 600, then
        # .5*1200 + .5*600 = 900 (values in uA, i.e. adc_field * 4 * 1e6).
        assert first_samples == [400_000_000.0, 600_000_000.0]
        assert second_samples == [900_000_000.0]

    def test_reading_of_the_full_adc_span_is_decoded(self, device):
        words = [raw_word(0, 0, 0), raw_word(0x3FFF, 0, 0xFF)]

        samples, digital = device.get_samples(raw_stream(words))

        assert samples == [0.0, 65_532_000_000.0]   # 16383 * 4 uA
        assert digital == [0, 255]
