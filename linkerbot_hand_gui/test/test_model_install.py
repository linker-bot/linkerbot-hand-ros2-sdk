import hashlib
import io
import multiprocessing

import pytest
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
