# test_ir.py
from robot.ir_cal import DEFAULT_TABLE, cm_to_voltage, load_table, median, voltage_to_cm

TABLE = load_table(DEFAULT_TABLE)


def test_table_points_round_trip():
    for d, v in TABLE:
        assert abs(voltage_to_cm(v, TABLE) - d) < 1e-6


def test_interpolates_between_points():
    d = voltage_to_cm((2.00 + 1.65) / 2, TABLE)     # halfway between 12 and 15 cm
    assert 12 < d < 15


def test_out_of_range_is_none():
    assert voltage_to_cm(3.0, TABLE) is None        # closer than 10 cm
    assert voltage_to_cm(0.2, TABLE) is None        # farther than 80 cm


def test_forward_model_folds_back_under_10cm():
    assert cm_to_voltage(5, TABLE) < cm_to_voltage(10, TABLE)


def test_median_rejects_spike():
    assert median([1.0, 1.0, 3.0, 1.0, 1.0]) == 1.0
