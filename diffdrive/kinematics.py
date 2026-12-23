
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

def saturate(v_left: float, v_right: float, v_max: float) -> tuple[float, float]:
    """Skalakan kedua roda secara proporsional agar tidak melebihi v_max.
    Rasio kiri/kanan dipertahankan sehingga arah belok robot tidak berubah.
    """
    peak = max(abs(v_left), abs(v_right))
    if peak <= v_max:
        return v_left, v_right
    k = v_max / peak
    return v_left * k, v_right * k


def inverse(v: float, w: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan v (m/s) dan w (rad/s) -> kecepatan roda kiri dan kanan (m/s)."""
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right



def odometry_from_ticks(
    ticks_l: int,
    ticks_r: int,
    ticks_per_rev: int,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float]:
    """Tick encoder -> (jarak tempuh m, perubahan heading rad)."""
    if ticks_per_rev <= 0 or wheel_radius <= 0 or wheel_base <= 0:
        raise ValueError("parameter robot harus lebih dari 0")
    meter_per_tick = 2 * math.pi * wheel_radius / ticks_per_rev
    d_left = ticks_l * meter_per_tick
    d_right = ticks_r * meter_per_tick
    distance = (d_left + d_right) / 2
    delta_theta = (d_right - d_left) / wheel_base
    return distance, delta_theta