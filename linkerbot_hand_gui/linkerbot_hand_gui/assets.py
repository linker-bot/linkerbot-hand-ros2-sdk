"""Pinned model catalog, safe HTTP paths and capability-checked joint binding."""

from __future__ import annotations

import hashlib
import json
import math
import os
from importlib.resources import files
from pathlib import Path
from xml.etree import ElementTree as ET

import yaml

from .poses import dashboard_model

_SIX_NAMES = ("thumb_flex", "thumb_abd", "index", "middle", "ring", "pinky")
_L20_NAMES = (
    "thumb_flex",
    "thumb_roll",
    "index_flex",
    "middle_flex",
    "ring_flex",
    "pinky_flex",
    "index_abd",
    "ring_abd",
    "pinky_abd",
    "thumb_rotation",
)
_EXPECTED = {"l6": _SIX_NAMES, "o6": _SIX_NAMES, "l20lite": _L20_NAMES}
# SDK protocol order differs from the upstream decoder's kinematic order.
_L30_JOINTS = {
    "thumb_root": "thumb_mcp",
    "thumb_tip": "thumb_dip",
    "thumb_abd": "thumb_cmc_yaw",
    "thumb_rotation": "thumb_cmc_roll",
    "ring_abd": "ring_mcp_roll",
    "ring_tip": "ring_pip",
    "ring_root": "ring_mcp_pitch",
    "middle_root": "middle_mcp_pitch",
    "middle_tip": "middle_pip",
    "pinky_root": "pinky_mcp_pitch",
    "pinky_tip": "pinky_pip",
    "pinky_abd": "pinky_mcp_roll",
    "middle_abd": "middle_mcp_roll",
    "index_abd": "index_mcp_roll",
    "index_root": "index_mcp_pitch",
    "index_tip": "index_pip",
    "wrist": "wrist_pitch",
}
# SDK joint name -> URDF joint name; raw increases toward the upper limit.
# The left/right URDFs already encode their mirrored rotation axes.
_O30_JOINTS = {
    "thumb_rotation": "thumb_cmc_roll",
    "thumb_roll": "thumb_cmc_yaw",
    "index_abd": "index_mcp_roll",
    "middle_abd": "middle_mcp_roll",
    "ring_abd": "ring_mcp_roll",
    "pinky_abd": "pinky_mcp_roll",
    "thumb_root1": "thumb_mcp",
    "index_root1": "index_mcp_pitch",
    "middle_root1": "middle_mcp_pitch",
    "ring_root1": "ring_mcp_pitch",
    "pinky_root1": "pinky_mcp_pitch",
    "index_root2": "index_pip",
    "middle_root2": "middle_pip",
    "ring_root2": "ring_pip",
    "pinky_root2": "pinky_pip",
    "thumb_tip": "thumb_ip",
    "index_tip": "index_dip",
    "middle_tip": "middle_dip",
    "ring_tip": "ring_dip",
    "pinky_tip": "pinky_dip",
}
FINGERS = ("thumb", "index", "middle", "ring", "pinky")


def package_share() -> Path:
    """Installed package resources; ordinary pip wheels need no ROS index."""
    return Path(str(files("linkerbot_hand_gui").joinpath("resources")))


def default_model_dir() -> Path:
    """Writable user data, independent from the installed Python package."""
    if os.name == "nt":
        base = Path(os.environ.get("LOCALAPPDATA", Path.home() / "AppData/Local"))
    else:
        base = Path(os.environ.get("XDG_DATA_HOME", Path.home() / ".local/share"))
    return base / "linkerbot-hand-web" / "models"


class ModelCatalog:
    def __init__(self, root: Path):
        self.root = root.resolve()
        self.manifest = {"models": {}, "files": {}, "revision": ""}
        self.error = "模型未安装"
        self._cache = {}
        self.token = ""
        manifest = self.root / "manifest.json"
        if not manifest.is_file():
            return
        try:
            manifest_bytes = manifest.read_bytes()
            value = json.loads(manifest_bytes)
            if not isinstance(value, dict):
                raise TypeError("manifest 必须是对象")
            if not isinstance(value.get("models"), dict) or not isinstance(
                value.get("files"), dict
            ):
                raise TypeError("manifest 格式无效")
            self.manifest = value
            for name, info in value["files"].items():
                path = self.file(name)
                if path.stat().st_size != info["bytes"]:
                    raise ValueError(f"文件尺寸不匹配: {name}")
                with path.open("rb") as stream:
                    digest = hashlib.sha256()
                    while chunk := stream.read(65536):
                        digest.update(chunk)
                if digest.hexdigest() != info["sha256"]:
                    raise ValueError(f"文件校验失败: {name}")
            if not isinstance(value.get("revision"), str):
                raise TypeError("manifest 缺少版本")
            for sides in value["models"].values():
                if not isinstance(sides, dict):
                    raise TypeError("型号目录格式无效")
                for relative in sides.values():
                    self.file(relative)
            self.token = hashlib.sha256(manifest_bytes).hexdigest()[:16]
            self.error = ""
        except (OSError, ValueError, KeyError, TypeError) as error:
            self.manifest = {"models": {}, "files": {}, "revision": ""}
            self.error = f"模型资源不可用: {error}"

    def file(self, name: str) -> Path:
        """Only serve pinned files; reject traversal, absolute paths and symlinks."""
        if name not in self.manifest["files"]:
            raise FileNotFoundError(name)
        if not isinstance(name, str) or Path(name).is_absolute():
            raise FileNotFoundError(str(name))
        path = (self.root / name).resolve()
        if not path.is_relative_to(self.root) or not path.is_file():
            raise FileNotFoundError(name)
        return path

    def describe(
        self, description: dict | None, device_info: dict | None = None
    ) -> dict:
        if not description:
            return {"available": False, "reason": "等待设备型号与侧别"}
        identity = description
        model = dashboard_model(identity["model"]).lower()
        # L30 configured side is not_applicable; only reported evidence can
        # choose the left/right model. Never infer it from a node ID.
        side = (device_info or {}).get("reported_side") or identity.get("side")
        key = (
            model,
            side,
            tuple(j["name"] for j in description["joints"]),
            tuple(
                (
                    j.get("raw_angle_range", {}).get("minimum"),
                    j.get("raw_angle_range", {}).get("maximum"),
                )
                for j in description["joints"]
            )
            if model in ("l30", "o30")
            else (),
        )
        if key in self._cache:
            return self._cache[key]
        paths = self.manifest["models"].get(model, {})
        relative = paths.get(side)
        if not relative:
            return {
                "available": False,
                "asset": model,
                "reason": (
                    "A30 暂无专用三维模型，可查看关节曲线"
                    if model == "a30"
                    else self.error or "未安装该型号或侧别的模型"
                ),
            }
        try:
            return self._describe_installed(description, relative, key, model, side)
        except (
            OSError,
            ValueError,
            KeyError,
            TypeError,
            ET.ParseError,
            yaml.YAMLError,
        ) as error:
            return {
                "available": False,
                "asset": model,
                "reason": f"模型配置不兼容: {error}",
            }

    def _describe_installed(self, device_description, relative, key, model, side):
        urdf = self.file(relative)
        root = ET.parse(urdf).getroot()
        prefix = "l" if side == "left" else "r"
        links = {node.attrib["name"] for node in root.findall("link")}
        # Finger identity -> distal URDF link. This tints the entire named
        # segment, not an uncalibrated contact surface or invented taxels.
        regions = {
            finger: f"{prefix}h_{finger}_distal"
            for finger in FINGERS
            if f"{prefix}h_{finger}_distal" in links
        }
        description = {
            "available": True,
            "asset": model,
            "urdf_url": f"/models/{relative}?v={self.token}",
            "revision": self.manifest["revision"],
            "binding": [],
            "tactile_links": regions,
            "pose_note": "关节映射尚未核对；模型保持初始姿态",
            "tactile_note": "点阵按指腹中央矩形近似定位，第 0 行朝指尖；标量按末节着色",
        }
        names = tuple(j["name"] for j in device_description["joints"])
        l30 = model == "l30" and names == tuple(_L30_JOINTS)
        o30 = (
            model == "o30"
            and len(names) == len(_O30_JOINTS)
            and set(names) == set(_O30_JOINTS)
        )
        if l30 or o30 or (model in _EXPECTED and names == _EXPECTED[model]):
            joint_nodes = {node.attrib["name"]: node for node in root.findall("joint")}
            if o30:
                channels = [_O30_JOINTS[name] for name in names]
            else:
                decoder = yaml.safe_load(
                    self.file(
                        relative.split(f"linkerhand_{model}/")[0]
                        + f"linkerhand_{model}/decoder.yaml"
                    ).read_text()
                )
                if not isinstance(decoder, dict):
                    raise TypeError("decoder 必须是对象")
                if decoder.get("convention") != "linear-fit-v0":
                    raise ValueError(f"{model}: unsupported decoder convention")
                channels = [x.replace("{S}", prefix) for x in decoder["channels"]]
                if l30:
                    channels = [f"{prefix}h_{_L30_JOINTS[name]}" for name in names]
            active = {
                name
                for name, joint in joint_nodes.items()
                if joint.get("type") != "fixed" and joint.find("mimic") is None
            }
            if set(channels) != active:
                raise ValueError(f"{model}: decoder/URDF joints disagree")
            if len(channels) != len(names):
                raise ValueError(f"{model}: decoder/capability widths disagree")
            for index, name in enumerate(channels):
                limit = joint_nodes[name].find("limit")
                if limit is None:
                    raise ValueError(f"{name}: missing URDF limit")
                lower, upper = (
                    float(limit.attrib["lower"]),
                    float(limit.attrib["upper"]),
                )
                if not (
                    math.isfinite(lower) and math.isfinite(upper) and lower < upper
                ):
                    raise ValueError(f"{name}: invalid URDF limit")
                binding = {
                    "index": index,
                    "joint": name,
                    "lower": lower,
                    "upper": upper,
                }
                if l30 or o30:
                    raw = device_description["joints"][index]["raw_angle_range"]
                    if not (
                        math.isfinite(raw["minimum"])
                        and math.isfinite(raw["maximum"])
                        and raw["minimum"] < raw["maximum"]
                    ):
                        raise ValueError(f"{name}: invalid raw range")
                    binding.update(
                        raw_minimum=raw["minimum"], raw_maximum=raw["maximum"]
                    )
                description["binding"].append(binding)
            description["pose_note"] = (
                "linear-fit-v0：按百分比与 URDF 限位显示，不代表标定后的物理角度"
            )
            if l30:
                description["pose_note"] = (
                    "按 SDK 通道语义映射、原始范围与 URDF 限位近似显示，非标定物理角度"
                )
            if o30:
                description["pose_note"] = (
                    "按 SDK 关节名、raw 范围与 URDF 限位近似显示；"
                    "弯曲关节 raw=0 伸直、raw=255 弯曲到底，非标定物理角度"
                )
        self._cache[key] = description
        return description
