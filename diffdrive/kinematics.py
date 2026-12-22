
import math


def forward(
    v_left: float,
    v_right: float,
    wheel_base: float
) -> tuple[float, float]:
    """Hitung kecepatan linear dan angular robot differential drive."""
    v = (v_right + v_left) / 2.0
    w = (v_right - v_left) / wheel_base
    return v, w


def integrate_pose(
    x: float,
    y: float,
    theta: float,
    v: float,
    w: float,
    dt: float
) -> tuple[float, float, float]:
    """Perbarui pose robot menggunakan integrasi Euler."""
    x_new = x + v * math.cos(theta) * dt
    y_new = y + v * math.sin(theta) * dt
    theta_new = theta + w * dt

    theta_new = math.atan2(
        math.sin(theta_new),
        math.cos(theta_new)
    )

    return x_new, y_new, theta_new
