"""Bit-field extraction: masks, two's complement, digital channels.

These helpers sit under ``get_samples``, so a silent change here corrupts every
measurement. Expectations are exact values, never a second copy of the formula.
"""

import pytest

from helpers import PER_RANGE_MODIFIERS, decode_device, raw_stream, raw_word
from ppk2 import MODIFIER_KEYS, RANGE_COUNT


@pytest.fixture
def device():
    return decode_device()


class TestTwosComplement:
    @pytest.mark.parametrize(
        "value, expected",
        [
            (0, 0),
            (1, 1),
            (0x7FFFFFFF, 2147483647),      # largest positive 32-bit value
            (0x80000000, -2147483648),     # sign bit alone
            (0x80000001, -2147483647),
            (0xFFFFFFFF, -1),
            (0xFF000000, -16777216),       # the logic-channel mask
        ],
    )
    def test_sign_bit_is_interpreted(self, device, value, expected):
        assert device._twos_comp(value) == expected


class TestGenerateMask:
    @pytest.mark.parametrize(
        "bits, pos, expected",
        [
            (14, 0, {"mask": 16383, "pos": 0}),        # MEAS_ADC
            (3, 14, {"mask": 114688, "pos": 14}),      # MEAS_RANGE, 0b111 << 14
            # MEAS_LOGIC: 0xFF000000 has bit 31 set, so the mask comes back
            # negative. Dropping the two's-complement step would leave it
            # positive and still mask correctly, which is why the value is
            # pinned rather than only its masking behaviour.
            (8, 24, {"mask": -16777216, "pos": 24}),
            (1, 0, {"mask": 1, "pos": 0}),
            (32, 0, {"mask": -1, "pos": 0}),
        ],
    )
    def test_mask_and_position(self, device, bits, pos, expected):
        assert device._generate_mask(bits, pos) == expected

    def test_masks_installed_by_the_constructor_are_the_documented_ones(self, device):
        assert device.MEAS_ADC == {"mask": 16383, "pos": 0}
        assert device.MEAS_RANGE == {"mask": 114688, "pos": 14}
        assert device.MEAS_LOGIC == {"mask": -16777216, "pos": 24}


class TestFieldExtraction:
    """The masks as the decode path applies them (``_handle_raw_data`` inlines
    them, so they are checked where they are actually used)."""

    def test_extracts_each_field_of_a_raw_reading(self, device):
        # R is the range index + 1 under this calibration, so the decoded
        # current also proves which range the extracted field selected.
        device = decode_device(modifiers=PER_RANGE_MODIFIERS)
        word = raw_word(adc_field=12345, measurement_range=2, digital_bits=0b10010011)

        # ADC field 12345 -> 12345 * 4 = 49380, / R2 (= 3), in uA.
        assert device._handle_raw_data(word, device._decode_context()) == (
            16_460_000_000.0, 0b10010011)

    def test_fields_do_not_bleed_into_each_other(self, device):
        # Every bit outside the ADC field is set: the ADC field must read 0.
        word = raw_word(adc_field=0, measurement_range=7, digital_bits=0xFF)

        assert device._handle_raw_data(word, device._decode_context()) == (0.0, 255)

    def test_bits_17_to_23_are_ignored(self, device):
        # The gap between the range field and the logic field belongs to no
        # channel; it must not shift into one.
        word = 0b1111111 << 17

        assert device._handle_raw_data(word, device._decode_context()) == (0.0, 0)


class TestRawWordDecoding:
    def test_sample_bytes_are_read_little_endian(self, device):
        # 0x01020304 as sent by the device. A big-endian read would see
        # 0x04030201, i.e. an ADC field of 0x0201 (513) instead of 0x0304 (772).
        samples, _ = device.get_samples(b"\x04\x03\x02\x01")

        assert samples == [772 * 4 * 1e6]

    def test_the_top_bit_is_not_a_sign_bit(self, device):
        # All eight digital channels high sets bit 31; a signed read would turn
        # the whole word negative and the ADC field with it.
        samples, digital = device.get_samples(
            raw_stream([raw_word(adc_field=1, measurement_range=0, digital_bits=0xFF)]))

        assert (samples, digital) == ([4 * 1e6], [255])


class TestDigitalChannels:
    def test_splits_bit_0_and_bit_1_into_two_rows(self, device):
        # Bit 0 is PPS (channel 0), bit 1 the serialized timestamp (channel 1).
        words = [0b00, 0b01, 0b10, 0b11]

        assert device.digital_channels(words) == [[0, 1, 0, 1],
                                                  [0, 0, 1, 1]]

    def test_higher_channels_are_dropped(self, device):
        # The PPK2 reports 8 digital channels; only the first two are wired.
        assert device.digital_channels([0b11111100]) == [[0], [0]]
        assert device.digital_channels([0b11111111]) == [[1], [1]]

    def test_sample_order_is_preserved(self, device):
        words = [0b01, 0b01, 0b11, 0b10, 0b00]

        assert device.digital_channels(words) == [[1, 1, 1, 0, 0],
                                                  [0, 0, 1, 1, 0]]

    def test_empty_input_yields_two_empty_rows(self, device):
        assert device.digital_channels([]) == [[], []]


class TestRangeModifiers:
    def test_terms_are_ordered_as_the_adc_formula_consumes_them(self, device):
        # One distinct value per term and per range: a swapped pair of terms or
        # a transposed lookup cannot survive this.
        device.modifiers = {
            key: {str(index): float(10 * index + position)
                  for index in range(RANGE_COUNT)}
            for position, key in enumerate(MODIFIER_KEYS)
        }

        assert device._range_modifiers() == [
            (0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0),
            (10.0, 11.0, 12.0, 13.0, 14.0, 15.0, 16.0),
            (20.0, 21.0, 22.0, 23.0, 24.0, 25.0, 26.0),
            (30.0, 31.0, 32.0, 33.0, 34.0, 35.0, 36.0),
            (40.0, 41.0, 42.0, 43.0, 44.0, 45.0, 46.0),
        ]

    def test_keys_are_the_ones_the_formula_names(self, device):
        assert MODIFIER_KEYS == ("O", "R", "GS", "GI", "S", "I", "UG")
        assert RANGE_COUNT == 5


class TestDecodeContext:
    def test_binds_the_masks_and_the_calibration_of_the_current_state(self, device):
        context = device._decode_context()

        assert context == (
            16383, 0,              # MEAS_ADC mask, pos
            114688, 14,            # MEAS_RANGE mask, pos
            -16777216, 24,         # MEAS_LOGIC mask, pos
            device._range_modifiers(),
        )

    def test_rereads_the_modifiers_on_every_call(self, device):
        # The docstring promises no cache: get_modifiers rewrites self.modifiers
        # mid-session and the next buffer must decode with the new calibration.
        before = device._decode_context()[6]
        device.modifiers["R"]["0"] = 2.0
        after = device._decode_context()[6]

        assert before[0] == (0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 1.0)
        assert after[0] == (0.0, 2.0, 0.0, 1.0, 0.0, 0.0, 1.0)
