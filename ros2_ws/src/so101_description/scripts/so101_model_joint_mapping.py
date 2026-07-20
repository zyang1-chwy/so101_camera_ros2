"""Pure helpers for mapping LeRobot-calibrated angles into SO-101 model space."""

from __future__ import annotations


STS3215_MAX_POSITION = 4095

# Joint limits authored by the SO-101 USD used in Isaac Lab.
SO101_USD_JOINT_LIMITS_DEG = {
    "shoulder_pan": (-110.0, 110.0),
    "shoulder_lift": (-100.0, 100.0),
    "elbow_flex": (-100.0, 90.0),
    "wrist_flex": (-95.0, 95.0),
    "wrist_roll": (-160.0, 160.0),
}


def calibrated_degrees_to_model_degrees(
    joint: str,
    calibrated_degrees: float,
    *,
    range_min: int,
    range_max: int,
    clip: bool = True,
) -> float:
    """Register a symmetric LeRobot degree span onto one USD joint range.

    LeRobot's degree mode centers an arm joint at the midpoint of its recorded
    encoder range.  That produces a symmetric source interval even when the
    model interval is asymmetric, as it is for ``elbow_flex`` (``[-100, 90]``
    degrees).  This affine mapping makes both endpoints and the midpoint agree.
    """
    if joint not in SO101_USD_JOINT_LIMITS_DEG:
        raise ValueError(f"Unsupported SO-101 arm joint: {joint}")
    if not 0 <= range_min < range_max <= STS3215_MAX_POSITION:
        raise ValueError(f"Invalid encoder range for {joint}: [{range_min}, {range_max}]")

    source_half_span = (range_max - range_min) * 180.0 / STS3215_MAX_POSITION
    source_value = float(calibrated_degrees)
    if clip:
        source_value = min(source_half_span, max(-source_half_span, source_value))

    normalized = (source_value + source_half_span) / (2.0 * source_half_span)
    target_low, target_high = SO101_USD_JOINT_LIMITS_DEG[joint]
    return target_low + normalized * (target_high - target_low)
