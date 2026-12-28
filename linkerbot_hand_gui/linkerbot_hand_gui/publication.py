"""Shared immutable display frames, selected details and bounded history deltas.

Capture/encoding use one worker; Viewer and notification state stay on the loop.
Store capture retains owned read-only samples;
no session-specific target is included in a shared encoded device fragment.
"""

from __future__ import annotations

import asyncio
import json
import logging
from dataclasses import dataclass, field

from .assets import ModelCatalog
from .store import StateStore
from .worker import Worker


def encode(value) -> str:
    return json.dumps(value, ensure_ascii=False, separators=(",", ":"), allow_nan=False)


def sample_key(sample: dict) -> tuple:
    meta = sample.get("meta", {})
    return (meta.get("connection_generation"), meta.get("sequence"))


@dataclass
class Viewer:
    selected: str | None = None
    metadata: dict[str, int] = field(default_factory=dict)
    history_device: tuple | None = None
    history_cursor: tuple | None = None


@dataclass
class Metadata:
    description: dict | None
    interfaces: dict
    catalog: ModelCatalog
    connection: dict
    version: int
    device_info: dict | None
    encoded: str


@dataclass
class DeviceFrame:
    overview: str
    detail: str | None
    metadata: Metadata
    history: list[dict]
    history_keys: list[tuple]
    # Different browsers commonly share the same history cursor. Encode each
    # requested suffix only once in this frame (bounded by session count).
    history_encoded: dict[int, str] = field(default_factory=dict)

    def history_json(self, start: int) -> str:
        if start not in self.history_encoded:
            self.history_encoded[start] = encode(self.history[start:])
        return self.history_encoded[start]


@dataclass
class Frame:
    version: int
    devices: dict[str, DeviceFrame]
    controls: dict
    identities: dict[str, tuple]
    runtime: str

    def message(self, session: str, viewer: Viewer) -> str:
        # Removed devices must not leave unbounded per-session metadata state.
        viewer.metadata = {
            k: v for k, v in viewer.metadata.items() if k in self.devices
        }
        selected = viewer.selected
        if selected is None and self.devices:
            selected = next(iter(self.devices))
        parts = []
        for name, device in self.devices.items():
            detailed = name == selected and device.detail is not None
            body = device.detail if detailed else device.overview
            if viewer.metadata.get(name) != device.metadata.version:
                body += "," + device.metadata.encoded
                viewer.metadata[name] = device.metadata.version
            lease, owner, target = self.controls[name]
            body += ',"busy":' + (
                "true" if lease is not None and lease != session else "false"
            )
            body += ',"target":' + (
                encode(target) if owner == session and target is not None else "null"
            )
            if detailed:
                identity = self.identities[name]
                reset = viewer.history_device != identity
                start = 0
                if not reset and viewer.history_cursor is not None:
                    try:
                        start = device.history_keys.index(viewer.history_cursor) + 1
                    except ValueError:
                        reset = True  # A slow consumer fell behind the bounded window.
                elif not reset and device.history_keys:
                    reset = True
                body += ',"history_reset":' + ("true" if reset else "false")
                body += ',"history":' + device.history_json(start)
                viewer.history_device = identity
                viewer.history_cursor = (
                    device.history_keys[-1] if device.history_keys else None
                )
            else:
                body += ',"history_reset":true,"history":[]'
            parts.append("{" + body + "}")
        if selected not in self.devices or self.devices[selected].detail is None:
            viewer.history_device = viewer.history_cursor = None
        return (
            '{"type":"state","protocol":2,"frame":'
            + str(self.version)
            + ',"devices":['
            + ",".join(parts)
            + '],"runtime":'
            + self.runtime
            + "}"
        )


class Publication:
    """One 20 Hz latest-frame producer shared by all WebSocket consumers."""

    def __init__(self, store: StateStore, catalog: ModelCatalog, hz: float):
        self.store, self.catalog, self.hz = store, catalog, hz
        self.viewers: dict[str, Viewer] = {}
        self.metadata: dict[str, Metadata] = {}
        self.version = 0
        self.capture_version = 0
        self.metadata_version = 0
        self.latest: Frame | None = None
        self.changed = asyncio.Event()
        self.wake = asyncio.Event()
        self.error: Exception | None = None
        self.payload_cache: dict[str, dict[str, tuple[dict, str]]] = {}

    def capture(self, selections: tuple[str | None, ...] | None = None) -> Frame:
        # Direct synchronous callers own Viewer access. run() always supplies
        # an event-loop snapshot so its worker never touches live viewers.
        if selections is None:
            selections = tuple(v.selected for v in self.viewers.values())
        details = {name for name in selections if name is not None}
        if None in selections:
            with self.store.lock:
                if self.store.devices:
                    details.add(next(iter(self.store.devices)))
        catalog = self.catalog  # One immutable catalog per capture, including reload.
        values, controls, runtime = self.store._capture_publication(details)
        devices, identities = {}, {}
        for value in values:
            name = value["id"]
            caps, connection = value.pop("description"), value.pop("connection")
            interfaces = value.pop("interfaces")
            info = value.pop("device_info")
            metadata = self.metadata.get(name)
            if (
                metadata is None
                or metadata.catalog is not catalog
                or metadata.description is not caps
                or metadata.interfaces != interfaces
                or metadata.connection != connection
                or metadata.device_info is not info
            ):
                self.metadata_version += 1
                metadata = Metadata(
                    caps,
                    interfaces,
                    catalog,
                    connection,
                    self.metadata_version,
                    info,
                    encode(
                        {
                            "description": caps,
                            "interfaces": interfaces,
                            "connection": connection,
                            "device_info": info,
                            "model": catalog.describe(caps, info),
                        }
                    )[1:-1],
                )
            history = value.pop("history")
            identities[name] = (name, value["epoch"], value["generation"])
            if name in details:
                streams = value.pop("streams")
                previous = self.payload_cache.get(name, {})
                cached, encoded_streams = {}, []
                for stream_name, stream in streams.items():
                    payload = stream["data"]
                    old = previous.get(stream_name)
                    encoded_payload = (
                        old[1]
                        if old is not None and old[0] is payload
                        else encode(payload)
                    )
                    cached[stream_name] = (payload, encoded_payload)
                    wrapper = encode({k: v for k, v in stream.items() if k != "data"})
                    encoded_streams.append(
                        encode(stream_name)
                        + ":"
                        + wrapper[:-1]
                        + ',"data":'
                        + encoded_payload
                        + "}"
                    )
                self.payload_cache[name] = cached
                detail = (
                    encode({**value, "detail": True})[1:-1]
                    + ',"streams":{'
                    + ",".join(encoded_streams)
                    + "}"
                )
            else:
                detail = None
            overview = encode(
                {**value, "detail": False, "streams": {}, "statuses": []}
            )[1:-1]
            devices[name] = DeviceFrame(
                overview, detail, metadata, history, [sample_key(s) for s in history]
            )
        self.payload_cache = {
            name: value
            for name, value in self.payload_cache.items()
            if name in details and name in devices
        }
        self.metadata = {name: d.metadata for name, d in devices.items()}
        self.capture_version += 1
        return Frame(
            self.capture_version, devices, controls, identities, encode(runtime)
        )

    async def run(self):
        loop = asyncio.get_running_loop()
        worker = Worker("hand-web-frames")
        try:
            while True:
                if not self.viewers:
                    self.wake.clear()
                    await self.wake.wait()
                selections = tuple(v.selected for v in self.viewers.values())
                started = loop.time()
                try:
                    frame = await asyncio.shield(
                        worker.submit(self.capture, selections)
                    )
                    self.latest = frame
                    self.version = frame.version
                    self.error = None
                except Exception as error:
                    self.error = error
                    logging.getLogger(__name__).exception(
                        "Display frame generation failed"
                    )
                event, self.changed = self.changed, asyncio.Event()
                event.set()
                # Skip missed periods. Only one capture exists, never a backlog.
                await asyncio.sleep(max(0, 1 / self.hz - (loop.time() - started)))
        finally:
            await worker.close()

    async def next(self, version: int) -> Frame:
        while self.latest is None or self.latest.version == version:
            if self.error is not None:
                raise self.error
            await self.changed.wait()
        if self.error is not None:
            raise self.error
        return self.latest
