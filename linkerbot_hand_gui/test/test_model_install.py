import hashlib
import io
import json
import multiprocessing

import pytest
from linkerbot_hand_gui.assets import ModelCatalog
from linkerbot_hand_gui.model_install import ModelInstaller, _install_lock


def hold_directory(root, ready, release):
    with _install_lock(root):
        ready.set()
        release.wait(10)


def test_concurrent_install_and_verified_retry(tmp_path, monkeypatch):
    installer = ModelInstaller(tmp_path)
    name = "linkerhand_test/model.urdf"
    data = b"<robot/>"
    installer.index = {
        "revision": "test",
        "models": {"test": {"left": name, "right": name}},
        "files": {
            name: {"bytes": len(data), "sha256": hashlib.sha256(data).hexdigest()}
        },
    }
    ctx = multiprocessing.get_context("spawn")
    ready, release = ctx.Event(), ctx.Event()
    process = ctx.Process(target=hold_directory, args=(tmp_path, ready, release))
    process.start()
    try:
        assert ready.wait(10)
        with pytest.raises(ValueError, match="另一个进程"):
            installer.install("test")
    finally:
        release.set()
        process.join(10)
    assert process.exitcode == 0
    calls = []

    def download(url, **kwargs):
        calls.append(url)
        return io.BytesIO(data)

    monkeypatch.setattr("urllib.request.urlopen", download)
    installer.stopping.set()
    with pytest.raises(InterruptedError):
        installer.install("test")
    assert not list(tmp_path.glob(".download-*"))
    installer.stopping.clear()
    first = installer.install("test")
    second = installer.install("test")
    assert first.token == second.token
    assert len(calls) == len(list((tmp_path / "versions").iterdir())) == 1


def model_catalog(root, model, urdf, decoder=None):
    name = f"linkerhand_{model}/hand.urdf"
    resources = {name: urdf}
    if decoder is not None:
        resources[f"linkerhand_{model}/decoder.yaml"] = decoder
    files = {}
    for relative, text in resources.items():
        data = text.encode()
        path = root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        files[relative] = {
            "bytes": len(data),
            "sha256": hashlib.sha256(data).hexdigest(),
        }
    (root / "manifest.json").write_text(
        json.dumps(
            {
                "revision": "test",
                "models": {model: {"left": name, "right": name}},
                "files": files,
            }
        )
    )
    return ModelCatalog(root)


@pytest.mark.parametrize("side", ["left", "right"])
def test_o30_without_verified_decoder_remains_displayable(tmp_path, side):
    catalog = model_catalog(
        tmp_path, "o30", '<robot name="o30"><link name="hand_base_link"/></robot>'
    )
    description = catalog.describe(
        {
            "model": "O30",
            "side": side,
            "joints": [{"name": "thumb_rotation"}],
        }
    )
    assert not catalog.error
    assert description["available"]
    assert description["binding"] == []
    assert "尚未核对" in description["pose_note"]
    assert description["urdf_url"].startswith("/models/linkerhand_o30/hand.urdf?")


O30_CHANNELS = (
    ("thumb_rotation", "thumb_cmc_roll"),
    ("thumb_roll", "thumb_cmc_yaw"),
    ("index_abd", "index_mcp_roll"),
    ("middle_abd", "middle_mcp_roll"),
    ("ring_abd", "ring_mcp_roll"),
    ("pinky_abd", "pinky_mcp_roll"),
    ("thumb_root1", "thumb_mcp"),
    ("index_root1", "index_mcp_pitch"),
    ("middle_root1", "middle_mcp_pitch"),
    ("ring_root1", "ring_mcp_pitch"),
    ("pinky_root1", "pinky_mcp_pitch"),
    ("index_root2", "index_pip"),
    ("middle_root2", "middle_pip"),
    ("ring_root2", "ring_pip"),
    ("pinky_root2", "pinky_pip"),
    ("thumb_tip", "thumb_ip"),
    ("index_tip", "index_dip"),
    ("middle_tip", "middle_dip"),
    ("ring_tip", "ring_dip"),
    ("pinky_tip", "pinky_dip"),
)


@pytest.fixture
def o30_catalog(tmp_path):
    # Kinematic declaration order deliberately differs from SDK channel order.
    urdf = '<robot name="o30"><link name="base"/>'
    for _, joint in sorted(O30_CHANNELS):
        urdf += (
            f'<link name="{joint}_link"/>'
            f'<joint name="{joint}" type="revolute">'
            f'<parent link="base"/><child link="{joint}_link"/>'
            '<limit lower="-0.2" upper="1.4" effort="1" velocity="1"/>'
            "</joint>"
        )
    urdf += "</robot>"
    description = {
        "model": "O30",
        "side": "left",
        "joints": [
            {"name": name, "raw_angle_range": {"minimum": 0, "maximum": 255}}
            for name, _ in O30_CHANNELS
        ],
    }
    return model_catalog(tmp_path, "o30", urdf), description


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("reordered", [False, True])
def test_o30_binds_all_channels_by_name_with_increasing_raw(
    o30_catalog, side, reordered
):
    catalog, description = o30_catalog
    description["side"] = side
    expected = list(O30_CHANNELS)
    if reordered:
        description["joints"].reverse()
        expected.reverse()
    description = catalog.describe(description)
    assert description["available"], description
    assert len(description["binding"]) == 20
    for index, ((_, urdf_name), binding) in enumerate(
        zip(expected, description["binding"], strict=True)
    ):
        assert binding == {
            "index": index,
            "joint": urdf_name,
            "lower": -0.2,
            "upper": 1.4,
            "raw_minimum": 0,
            "raw_maximum": 255,
        }
    assert "raw=0 伸直、raw=255 弯曲到底" in description["pose_note"]


def test_o30_cached_binding_follows_raw_range_changes(o30_catalog):
    catalog, description = o30_catalog
    first = catalog.describe(description)
    description["joints"][0]["raw_angle_range"]["maximum"] = 200
    second = catalog.describe(description)
    assert first["binding"][0]["raw_maximum"] == 255
    assert second["binding"][0]["raw_maximum"] == 200


@pytest.mark.parametrize(
    "raw_range",
    [
        {"minimum": 0, "maximum": 0},
        {"minimum": 255, "maximum": 0},
        {"minimum": float("nan"), "maximum": 255},
        {"minimum": 0, "maximum": float("inf")},
        {"minimum": 0},
    ],
)
def test_o30_invalid_raw_ranges_do_not_produce_bindings(o30_catalog, raw_range):
    catalog, description = o30_catalog
    description["joints"][0]["raw_angle_range"] = raw_range
    description = catalog.describe(description)
    assert not description["available"]
    assert "模型配置不兼容" in description["reason"]


def test_o30_urdf_joint_mismatch_is_rejected(o30_catalog):
    catalog, description = o30_catalog
    path = catalog.file("linkerhand_o30/hand.urdf")
    path.write_text(path.read_text().replace('name="thumb_ip"', 'name="unknown"'))
    description = catalog.describe(description)
    assert not description["available"]
    assert "URDF joints disagree" in description["reason"]


@pytest.mark.parametrize("model,asset", [("L6", "l6"), ("O6B", "o6")])
@pytest.mark.parametrize("include_decoder", [False, True])
def test_existing_pose_binding_still_requires_valid_decoder(
    tmp_path, model, asset, include_decoder
):
    names = ("thumb_flex", "thumb_abd", "index", "middle", "ring", "pinky")
    urdf = f'<robot name="{asset}"><link name="base"/>'
    for name in names:
        urdf += (
            f'<link name="{name}"/>'
            f'<joint name="lh_{name}" type="revolute">'
            '<parent link="base"/>'
            f'<child link="{name}"/>'
            '<limit lower="0" upper="1" effort="1" velocity="1"/>'
            "</joint>"
        )
    urdf += "</robot>"
    decoder = json.dumps(
        {"convention": "linear-fit-v0", "channels": ["{S}h_" + n for n in names]}
    )
    catalog = model_catalog(tmp_path, asset, urdf, decoder if include_decoder else None)
    description = catalog.describe(
        {
            "model": model,
            "side": "left",
            "joints": [{"name": n} for n in names],
        }
    )
    assert description["available"] is include_decoder
    assert description["asset"] == asset
    if include_decoder:
        assert [item["joint"] for item in description["binding"]] == [
            "lh_" + n for n in names
        ]
    else:
        assert "decoder.yaml" in description["reason"]
