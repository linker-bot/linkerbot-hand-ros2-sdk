"""JSON projection without losing ROS uint64 counters in JavaScript."""

from __future__ import annotations

import math
from collections.abc import Mapping


def to_wire(value, field_type: str = ""):
    """Keep missing/non-finite readings null and uint64 identity as strings."""
    if hasattr(value, "get_fields_and_field_types"):
        return {
            key: to_wire(getattr(value, key), kind)
            for key, kind in value.get_fields_and_field_types().items()
        }
    if isinstance(value, Mapping):
        return {key: to_wire(item) for key, item in value.items()}
    if isinstance(value, str) or value is None or isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        if "uint64" in field_type or "int64" in field_type:
            return str(value)
        return value if math.isfinite(value) else None
    return [to_wire(item, field_type) for item in value]
