"""Whole-hand targets for the Web joint controls."""

# (open, fist) in raw units keyed by SDK joint name. Except for O30, these
# come from Dashboard's 5 and 握拳_Fist, scaled by each joint's min/max.
# L20 thumb_yaw maps to thumb_rotation.
_PRESETS: dict[str, dict[str, tuple[int, int]]] = {
    "L6": {
        "thumb_flex": (255, 0),
        "thumb_abd": (255, 160),
        "index": (255, 26),
        "middle": (255, 28),
        "ring": (255, 25),
        "pinky": (255, 25),
    },
    "O6": {
        "thumb_flex": (255, 75),
        "thumb_abd": (255, 195),
        "index": (255, 26),
        "middle": (255, 28),
        "ring": (255, 25),
        "pinky": (255, 25),
    },
    "L20Lite": {
        "thumb_flex": (255, 63),
        "thumb_roll": (255, 255),
        "index_flex": (254, 0),
        "middle_flex": (255, 0),
        "ring_flex": (255, 0),
        "pinky_flex": (255, 0),
        "index_abd": (254, 201),
        "ring_abd": (113, 128),
        "pinky_abd": (190, 127),
        "thumb_rotation": (255, 255),
    },
    "L20": {
        "thumb_rotation": (255, 255),
        "thumb_roll": (128, 128),
        "thumb_root": (255, 187),
        "thumb_tip": (255, 110),
        "index_abd": (163, 128),
        "index_root": (255, 13),
        "index_tip": (255, 12),
        "middle_abd": (129, 128),
        "middle_root": (255, 0),
        "middle_tip": (255, 12),
        "ring_abd": (86, 128),
        "ring_root": (255, 5),
        "ring_tip": (255, 2),
        "pinky_abd": (62, 128),
        "pinky_root": (255, 15),
        "pinky_tip": (255, 9),
    },
    "O20": {
        "thumb_mcp": (49, 74),
        "thumb_ip": (0, 150),
        "thumb_roll": (0, 90),
        "thumb_rotation": (37, 42),
        "index_abd": (14, 0),
        "index_mcp": (0, 142),
        "index_pip": (0, 154),
        "middle_abd": (2, 0),
        "middle_mcp": (0, 166),
        "middle_pip": (0, 143),
        "ring_abd": (-9, 0),
        "ring_mcp": (0, 170),
        "ring_pip": (0, 150),
        "pinky_abd": (-11, 0),
        "pinky_mcp": (0, 169),
        "pinky_dip": (0, 170),
    },
    "L30": {
        "thumb_root": (0, 550),
        "thumb_tip": (0, 1200),
        "thumb_abd": (0, 0),
        "thumb_rotation": (0, 0),
        "ring_abd": (7, 11),
        "ring_tip": (0, 1386),
        "ring_root": (0, 1489),
        "middle_root": (0, 1565),
        "middle_tip": (0, 1352),
        "pinky_root": (4, 1470),
        "pinky_tip": (0, 1361),
        "pinky_abd": (-58, -8),
        "middle_abd": (-1, -1),
        "index_abd": (68, 1),
        "index_root": (0, 1016),
        "index_tip": (17, 1206),
        "wrist": (-10, -10),
    },
    # O30 uses explicit raw targets in channel order 01–20 for both hands.
    "O30": {
        "thumb_rotation": (54, 97),
        "thumb_roll": (6, 76),
        "index_abd": (147, 78),
        "middle_abd": (126, 90),
        "ring_abd": (112, 77),
        "pinky_abd": (89, 34),
        "thumb_root1": (160, 146),
        "index_root1": (0, 232),
        "middle_root1": (0, 222),
        "ring_root1": (0, 220),
        "pinky_root1": (0, 222),
        "index_root2": (0, 231),
        "middle_root2": (0, 229),
        "ring_root2": (0, 219),
        "pinky_root2": (0, 221),
        "thumb_tip": (0, 114),
        "index_tip": (0, 230),
        "middle_tip": (0, 225),
        "ring_tip": (0, 219),
        "pinky_tip": (0, 219),
    },
}


def pose_unavailable(description: dict) -> str:
    """Return the same rejection reason for the controls and the send path."""
    model = description["model"]
    preset = _PRESETS.get(model)
    if not preset:
        return f"缺少 {model} 预设"
    joints = description["joints"]
    if len(joints) != len(preset) or {j["name"] for j in joints} != preset.keys():
        return "关节与整手预设不匹配"
    return ""


def pose_values(description: dict, pose: str) -> list[int]:
    reason = pose_unavailable(description)
    if reason:
        raise ValueError(reason)
    if pose not in ("open", "fist"):
        raise ValueError("未知的整手预设")
    preset = _PRESETS[description["model"]]
    column = 0 if pose == "open" else 1
    return [preset[joint["name"]][column] for joint in description["joints"]]
