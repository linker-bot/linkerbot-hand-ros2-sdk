"""Download pinned official files, publish a complete manifest only after checks."""

from __future__ import annotations

import copy
import hashlib
import json
import os
import shutil
import tempfile
import threading
import time
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from pathlib import Path
from uuid import uuid4

from .assets import ModelCatalog, package_share

MODEL_BASE_URL = "https://doc.linkerhub.work/linker-dashboard/hand-models"


@contextmanager
def _install_lock(root):
    # Keep the lock file in place: unlinking it could split writers across inodes.
    with (root / ".install.lock").open("a+b") as stream:
        try:
            if os.name == "nt":
                import msvcrt

                stream.seek(0)
                msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl

                fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except (BlockingIOError, PermissionError) as error:
            raise ValueError("模型目录正由另一个进程安装，请稍后重试") from error
        yield


class ModelInstaller:
    def __init__(self, root: Path):
        self.root = root.resolve()
        self.index = json.loads((package_share() / "model-index.json").read_text())
        self.stopping = threading.Event()
        self.lock = threading.Lock()
        self.state = {"state": "idle", "downloaded": 0, "total": 0, "error": ""}

    def status(self):
        with self.lock:
            return dict(self.state)

    def update(self, **values):
        with self.lock:
            self.state.update(values)

    def choices(self):
        return [
            {
                "model": model,
                "bytes": sum(
                    info["bytes"]
                    for name, info in self.index["files"].items()
                    if name.startswith(f"linkerhand_{model}/")
                ),
            }
            for model in self.index["models"]
        ]

    def install(self, model):
        if model not in self.index["models"]:
            raise ValueError("该型号尚无可下载安装的官方模型")
        entries = {
            name: info
            for name, info in self.index["files"].items()
            if name.startswith(f"linkerhand_{model}/")
        }
        total = sum(info["bytes"] for info in entries.values())
        self.update(
            state="downloading", model=model, downloaded=0, total=total, error=""
        )
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            with _install_lock(self.root):
                return self._install_locked(model, entries)
        except Exception as error:
            self.update(state="failed", error=str(error))
            raise

    def _install_locked(self, model, entries):
        old = ModelCatalog(self.root)
        if (self.root / "manifest.json").exists() and old.error:
            raise ValueError("现有模型目录校验失败，请先修复或选择空目录；未覆盖原模型")
        sides = self.index["models"][model]
        installed = old.manifest["models"].get(model, {})
        left = installed.get("left", "")
        prefix = left.removesuffix(sides["left"])
        if (
            old.manifest["revision"] == self.index["revision"]
            and installed == {side: prefix + path for side, path in sides.items()}
            and all(
                old.manifest["files"].get(prefix + name) == info
                for name, info in entries.items()
            )
        ):
            self.update(
                state="complete",
                downloaded=sum(info["bytes"] for info in entries.values()),
            )
            return old
        downloaded = 0
        deadline = time.monotonic() + 300
        target = None
        committed = False
        try:
            with tempfile.TemporaryDirectory(
                prefix=".download-", dir=self.root
            ) as temporary:
                stage = Path(temporary)

                def fetch(entry):
                    nonlocal downloaded
                    if self.stopping.is_set():
                        raise InterruptedError("服务关闭，已停止下载")
                    name, info = entry
                    path = stage / name
                    path.parent.mkdir(parents=True, exist_ok=True)
                    url = f"{MODEL_BASE_URL}/{self.index['revision']}/{name}"
                    digest = hashlib.sha256()
                    count = 0
                    with (
                        urllib.request.urlopen(url, timeout=15) as response,
                        path.open("wb") as output,
                    ):
                        while chunk := response.read(65536):
                            if self.stopping.is_set():
                                raise InterruptedError("服务关闭，已停止下载")
                            if time.monotonic() > deadline:
                                raise TimeoutError("模型下载超过五分钟，请重试")
                            count += len(chunk)
                            if count > info["bytes"]:
                                raise ValueError(f"下载大小不匹配: {name}")
                            digest.update(chunk)
                            output.write(chunk)
                            with self.lock:
                                downloaded += len(chunk)
                                self.state["downloaded"] = downloaded
                    if count != info["bytes"] or digest.hexdigest() != info["sha256"]:
                        raise ValueError(f"文件校验失败: {name}")

                # Fixed four-file concurrency hides network latency without unbounded jobs.
                with ThreadPoolExecutor(
                    max_workers=4, thread_name_prefix="hand-web-download"
                ) as downloads:
                    list(downloads.map(fetch, entries.items()))
                self.update(state="validating")
                manifest = {
                    **self.index,
                    "models": {model: self.index["models"][model]},
                    "files": entries,
                }
                (stage / "manifest.json").write_text(json.dumps(manifest))
                checked = ModelCatalog(stage)
                if checked.error:
                    raise ValueError(checked.error)
                merged = copy.deepcopy(old.manifest)
                prefix = f"versions/{self.index['revision']}-{uuid4().hex}/"
                target = self.root / prefix
                target.parent.mkdir(parents=True, exist_ok=True)
                # New immutable paths keep existing rendered models valid throughout.
                target.mkdir(parents=True)
                shutil.move(
                    str(stage / f"linkerhand_{model}"),
                    str(target / f"linkerhand_{model}"),
                )
                merged["revision"] = self.index["revision"]
                merged["models"][model] = {
                    side: prefix + path
                    for side, path in self.index["models"][model].items()
                }
                merged["files"].update(
                    {prefix + name: info for name, info in entries.items()}
                )
                manifest_temp = stage / "merged.json"
                manifest_temp.write_text(json.dumps(merged, indent=2) + "\n")
                os.replace(manifest_temp, self.root / "manifest.json")
                committed = True
                self.update(state="complete")
                return ModelCatalog(self.root)
        finally:
            if target is not None and not committed:
                shutil.rmtree(target, ignore_errors=True)
