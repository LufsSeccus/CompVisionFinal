from rrr_arm_hmi import auto_calibration as A
from rrr_arm_hmi import kinematics as K


def test_every_move_is_possible_and_travels_high():
    for grip_z in (-20, -10, 10):
        low, why = A.lowest_on_the_way(A.fetch(grip_z) + A.tour(A.grid(), grip_z, 50), K.Joints(0, 30, 60))
        assert why == "" and low >= 40


def test_block_is_dropped_before_each_look_and_fetched_after():
    items = A.tour(A.grid(), -10, 50)
    looks = [i for i, s in enumerate(items) if isinstance(s, A.Look)]
    assert [items[i].index for i in looks] == list(range(9))
    for i in looks:
        assert "Let go" in [getattr(s, "text", "") for s in items[i - 4:i]]
        put, aside = items[i - 4].tip, items[i - 1].tip
        assert ((put[0] - aside[0]) ** 2 + (put[1] - aside[1]) ** 2) ** 0.5 > 100     # out of the way


def test_impossible_plan_is_reported():
    assert A.lowest_on_the_way(A.tour([(60.0, 0.0)], -10, 50), K.Joints(0, 30, 60))[1] != ""
