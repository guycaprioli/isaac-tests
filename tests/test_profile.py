"""cell.profile: the one-line trapezoid and the blended chain of lines (area 4 step 2)."""
import math

import pytest

from cell.profile import multi_trapezoid, trapezoid


def speed_at(arc, t, h=1e-4):
    return (arc(t + h) - arc(t - h)) / (2 * h)


def test_one_segment_is_the_plain_trapezoid():
    T1, s = trapezoid(140.0, 80.0, 1000.0)
    T2, arc, junctions = multi_trapezoid([(140.0, 80.0, 1000.0)])
    assert abs(T1 - T2) < 1e-9 and junctions == [0.0]
    for t in (0.0, 0.05, 0.5, 1.0, 1.5, T1):
        assert abs(s(t) * 140.0 - arc(t)) < 1e-6


def test_blended_descend_is_faster_than_one_slow_line_and_continuous_at_the_junction():
    T_slow, _ = trapezoid(140.0, 80.0, 1000.0)                      # today's descend: 140 mm at the slow speed
    T, arc, junctions = multi_trapezoid([(120.0, 250.0, 2500.0), (20.0, 80.0, 1000.0)])
    assert T < T_slow - 0.8, (T, T_slow)                             # about 0.85 s against 1.83 s
    assert junctions == pytest.approx([80.0, 0.0])
    assert arc(0.0) == 0.0 and arc(T) == pytest.approx(140.0) and arc(T + 1) == pytest.approx(140.0)
    ts = [T * i / 400 for i in range(401)]
    arcs = [arc(t) for t in ts]
    assert all(b >= a - 1e-9 for a, b in zip(arcs, arcs[1:]))      # monotone
    # the junction is where the arc reaches 120 mm; the speed there is the slow speed on both sides
    t_j = next(t for t in ts if arc(t) >= 120.0 - 1e-6)
    h = 1e-4
    assert (arc(t_j) - arc(t_j - h)) / h == pytest.approx(80.0, abs=1.0)       # arriving at the slow speed
    assert (arc(t_j + h) - arc(t_j)) / h == pytest.approx(80.0, abs=1.0)       # leaving at the same speed
    assert speed_at(arc, t_j - 0.05) > 150.0                                  # 50 ms earlier it was still braking from 250
    assert max(speed_at(arc, t) for t in ts[1:-1]) <= 250.0 + 1.0
    assert speed_at(arc, T - 0.001) < 5.0                            # brakes to rest at the end only


def test_a_short_first_segment_limits_the_junction_speed():
    # 1 mm at 2500 mm/s^2 reaches sqrt(2 a d) = 70.7 mm/s, under the 80 of the next segment
    T, arc, junctions = multi_trapezoid([(1.0, 250.0, 2500.0), (20.0, 80.0, 1000.0)])
    assert junctions[0] == pytest.approx(math.sqrt(2 * 2500.0 * 1.0), abs=1e-6)
    assert arc(T) == pytest.approx(21.0)


def test_a_short_last_segment_limits_the_junction_speed():
    # the last 2 mm must brake from the junction speed to rest at 1000 mm/s^2: at most 63.2 mm/s
    T, arc, junctions = multi_trapezoid([(120.0, 250.0, 2500.0), (2.0, 80.0, 1000.0)])
    assert junctions[0] == pytest.approx(math.sqrt(2 * 1000.0 * 2.0), abs=1e-6)
    assert arc(T) == pytest.approx(122.0)


def test_zero_length_segments_are_dropped():
    T1, s = trapezoid(20.0, 80.0, 1000.0)
    T2, arc, junctions = multi_trapezoid([(0.0, 250.0, 2500.0), (20.0, 80.0, 1000.0)])
    assert abs(T1 - T2) < 1e-9 and junctions == [0.0]
    assert multi_trapezoid([]) [0] == 0.0


def test_bad_speeds_are_refused():
    with pytest.raises(ValueError):
        multi_trapezoid([(10.0, 0.0, 1000.0)])
