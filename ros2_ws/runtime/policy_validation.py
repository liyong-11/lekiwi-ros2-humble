"""Hardware-free deployment compatibility checks before opening a robot."""

from lerobot.configs.types import FeatureType

IMAGE_PREFIX = "observation.images."


def validate_policy_cameras(policy_config, cameras):
    """Reject incompatible image names/shapes before weights or hardware are loaded."""
    expected = {}
    for key, feature in (policy_config.image_features or {}).items():
        if not key.startswith(IMAGE_PREFIX):
            raise ValueError(f"Unsupported policy camera feature name: {key}")
        expected[key[len(IMAGE_PREFIX):]] = tuple(feature.shape)
    actual = {name: (3, camera.height, camera.width) for name, camera in cameras.items()}
    if set(expected) != set(actual):
        raise ValueError(
            f"Policy camera names {sorted(expected)} do not match runtime cameras {sorted(actual)}. "
            "Use a checkpoint trained with the configured camera roles."
        )
    for name, shape in expected.items():
        if shape != actual[name]:
            raise ValueError(
                f"Policy camera shape mismatch for {name}: checkpoint expects {shape}, "
                f"runtime provides {actual[name]} (C,H,W)."
            )


def validate_policy_state_action(policy_config):
    """ACT observes and predicts the six SO101 joints; base input stays on the keyboard."""
    inputs = policy_config.input_features or {}
    outputs = policy_config.output_features or {}
    for key, feature in inputs.items():
        if key != "observation.state" and (not key.startswith(IMAGE_PREFIX) or feature.type != FeatureType.VISUAL):
            raise ValueError(f"Unsupported ACT input feature: {key}")
    unexpected_outputs = outputs.keys() - {"action"}
    if unexpected_outputs:
        raise ValueError(f"Unsupported ACT output features: {sorted(unexpected_outputs)}")

    for key, features, expected_type in (
        ("observation.state", inputs, FeatureType.STATE),
        ("action", outputs, FeatureType.ACTION),
    ):
        feature = features.get(key)
        shape = getattr(feature, "shape", None)
        if not isinstance(shape, (tuple, list)) or tuple(shape) != (6,):
            raise ValueError(
                f"Policy {key} shape mismatch: checkpoint provides {shape}, "
                "Arm-only ACT requires (6,) (six joint positions; base velocities are excluded)."
            )
        if feature.type != expected_type:
            raise ValueError(f"Policy {key} must have feature type {expected_type.value}")
