import math

TARGET_DIST = 1.0   # 유지 거리 (m)
DEADBAND = 0.15     # 오차가 이보다 작으면 정지 (떨림 방지)
MAX_V = 0.4         # 선속도 상한 (m/s)
MAX_W = 1.0         # 각속도 상한 (rad/s)
KP_V = 0.8          # 거리 P 게인
KP_W = 1.5          # 방향 P 게인
STOP_DIST = 0.4     # 전방 장애물 정지 거리 (m)


def clamp(value, limit):
    # value가 limit보다 크면 limit, -limit보다 작으면 -limit
    return max(-limit, min(limit, value))


def follow_cmd(x, y, front_min):
    dist = math.hypot(x, y)       # 피타고라스: 사람까지 직선거리
    angle = math.atan2(y, x)      # 사람이 있는 방향 (왼쪽이 +)

    # 방향: 사람이 옆에 있을수록 크게 회전
    w = clamp(KP_W * angle, MAX_W)

    # 거리: 1 m보다 멀수록 빨리 전진
    err = dist - TARGET_DIST
    if abs(err) < DEADBAND:       # 거의 1 m면 정지
        v = 0.0
    else:
        v = clamp(KP_V * err, MAX_V)
    v = max(v, 0.0)               # 너무 가까워도 후진은 안 함

    if front_min < STOP_DIST:     # 앞에 장애물이 있으면 전진 금지 (회전은 허용)
        v = 0.0

    return v, w