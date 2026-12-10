from cart_core.follow_logic import follow_cmd


def test_far_target_is_capped():
    v, w = follow_cmd(2.0, 0.0, 5.0)
    assert v == 0.4 and w == 0.0     # 멀면 상한 속도


def test_near_target_stops():
    v, _ = follow_cmd(1.05, 0.0, 5.0)
    assert v == 0.0                  # 1 m 근처면 정지 (데드밴드)


def test_too_close_no_reverse():
    v, _ = follow_cmd(0.5, 0.0, 5.0)
    assert v == 0.0                  # 가까워도 후진 안 함


def test_obstacle_stops():
    v, _ = follow_cmd(2.0, 0.0, 0.3)
    assert v == 0.0                  # 전방 장애물이면 정지


def test_turn_left():
    _, w = follow_cmd(2.0, 0.5, 5.0)
    assert w > 0                     # 사람이 왼쪽이면 왼쪽 회전