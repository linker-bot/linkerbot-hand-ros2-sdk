"""Same-origin HTTP/WebSocket transport with bounded latest-state delivery."""

from __future__ import annotations

import asyncio
import contextlib
import json
import logging
import secrets
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path

from aiohttp import WSMsgType, web

from .assets import ModelCatalog, default_model_dir
from .model_install import ModelInstaller
from .publication import Publication, Viewer
from .store import MAX_SESSIONS, RequestError, StateStore
from .worker import Worker

FRAME_HZ = 20
SEND_TIMEOUT_S = 2.0


def create_app(
    store: StateStore, share: Path, runtime=None, *, model_dir: Path | None = None
) -> web.Application:
    model_root = default_model_dir() if model_dir is None else Path(model_dir)
    catalog = ModelCatalog(model_root)
    model_worker = Worker("hand-web-models")
    installer = ModelInstaller(model_root)
    installation = None
    sockets: set[web.WebSocketResponse] = set()
    publication = Publication(store, catalog, FRAME_HZ)
    commands = Worker("hand-web-commands", capacity=4)
    admitted = 0
    sessions = ThreadPoolExecutor(max_workers=1, thread_name_prefix="hand-web-sessions")

    async def session_call(function, *args):
        # At most MAX_SESSIONS admitted handlers can await this owner. Only
        # session bookkeeping may queue here, never hardware commands.
        future = asyncio.get_running_loop().run_in_executor(
            sessions, partial(function, *args)
        )
        return await asyncio.shield(future)

    def set_headers(response):
        response.headers.update(
            {
                "X-Content-Type-Options": "nosniff",
                "Referrer-Policy": "no-referrer",
                "Content-Security-Policy": (
                    "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; "
                    "img-src 'self' data: blob:; connect-src 'self' blob:; worker-src 'self' blob:; "
                    "frame-ancestors 'none'; object-src 'none'; base-uri 'none'"
                ),
            }
        )
        return response

    @web.middleware
    async def headers(request, handler):
        try:
            return set_headers(await handler(request))
        except web.HTTPException as error:
            set_headers(error)
            raise

    async def index(request):
        return web.FileResponse(
            share / "static" / "index.html", headers={"Cache-Control": "no-store"}
        )

    async def model_file(request):
        try:
            path = catalog.file(request.match_info["path"])
        except FileNotFoundError:
            raise web.HTTPNotFound() from None
        return web.FileResponse(path, headers={"Cache-Control": "private, no-cache"})

    async def model_settings(request):
        return web.json_response(
            {
                "directory": str(model_root.resolve()),
                "choices": installer.choices(),
                "installation": installer.status(),
                "error": catalog.error,
                "source_url": "https://github.com/linker-bot/linker-sim-assets",
            }
        )

    async def install_model(request):
        nonlocal installation
        if request.headers.get("Origin") != f"{request.scheme}://{request.host}":
            raise web.HTTPForbidden(text="same-origin browser request required")
        try:
            body = await request.json()
        except ValueError as error:
            raise web.HTTPBadRequest(text="需要 JSON 型号参数") from error
        model = body.get("model") if isinstance(body, dict) else None
        if not isinstance(model, str) or model not in installer.index["models"]:
            raise web.HTTPBadRequest(text="该型号暂无可下载模型")
        if installation is not None and not installation.done():
            raise web.HTTPConflict(text="已有模型正在安装")
        installer.update(state="queued", model=model, downloaded=0, total=0, error="")
        try:
            future = model_worker.submit(installer.install, model)
        except RequestError as error:
            installer.update(state="failed", error=str(error))
            raise web.HTTPConflict(text=str(error)) from error

        async def publish_installation():
            nonlocal catalog
            try:
                new_catalog = await asyncio.shield(future)
                catalog = new_catalog
                publication.catalog = new_catalog
            except Exception as error:  # noqa: BLE001 - report background download failure
                installer.update(state="failed", error=str(error))

        installation = asyncio.create_task(publish_installation())
        return web.json_response({"ok": True}, status=202)

    async def refresh_models(request):
        nonlocal catalog
        if request.headers.get("Origin") != f"{request.scheme}://{request.host}":
            raise web.HTTPForbidden(text="same-origin browser request required")
        try:
            new_catalog = await asyncio.shield(
                model_worker.submit(ModelCatalog, model_root)
            )
        except RequestError as error:
            raise web.HTTPConflict(text=str(error)) from error
        catalog = new_catalog
        publication.catalog = new_catalog
        return web.json_response(
            {"ok": not bool(catalog.error), "error": catalog.error}
        )

    async def connection(request):
        # A page from another origin cannot acquire a control session, even
        # when the user has a local console running in another browser tab.
        expected = f"{request.scheme}://{request.host}"
        if request.headers.get("Origin") != expected:
            raise web.HTTPForbidden(text="same-origin browser connection required")
        opening = asyncio.create_task(session_call(store.open_session))
        try:
            session = await asyncio.shield(opening)
        except asyncio.CancelledError:
            session = await opening
            await session_call(store.close_session, session)
            raise
        except RequestError as error:
            raise web.HTTPServiceUnavailable(text=str(error)) from error
        if not commands.accepting:
            await session_call(store.close_session, session)
            raise web.HTTPServiceUnavailable(text="服务正在关闭")
        # Large compressed frames run in aiohttp shielded background tasks.
        # Cancelling publication on browser disconnect can orphan that write
        # and its exception. Local latest-state delivery needs bounded sends,
        # so keep it uncompressed and cancellable through the normal path.
        ws = web.WebSocketResponse(heartbeat=10.0, max_msg_size=4096, compress=False)
        try:
            await ws.prepare(request)
        except BaseException:
            await session_call(store.close_session, session)
            raise
        if not commands.accepting:
            await ws.close(code=1001, message=b"server shutdown")
            await session_call(store.close_session, session)
            return ws
        sockets.add(ws)
        send_lock = asyncio.Lock()
        nonce = secrets.token_urlsafe(24)
        viewer = Viewer()
        publication.viewers[session] = viewer
        publication.wake.set()

        async def send(value):
            async with send_lock:
                await asyncio.wait_for(ws.send_json(value), timeout=SEND_TIMEOUT_S)

        async def publish():
            try:
                await send({"type": "hello", "nonce": nonce})
                version = publication.version
                while not ws.closed:
                    frame = await publication.next(version)
                    async with send_lock:
                        await asyncio.wait_for(
                            ws.send_str(frame.message(session, viewer)),
                            timeout=SEND_TIMEOUT_S,
                        )
                    version = frame.version
            except (ConnectionError, asyncio.TimeoutError):
                await ws.close(code=1001, message=b"state delivery timed out")
            except Exception:
                logging.getLogger(__name__).exception("Web state publication failed")
                await ws.close(code=1011, message=b"state publication failed")

        async def reply_operation(future, request_id):
            try:
                try:
                    result = await asyncio.shield(future)
                    response = {"ok": True, **result}
                except (ValueError, TypeError, KeyError) as error:
                    response = {"ok": False, "error": str(error)}
                await send({"type": "result", "request_id": request_id, **response})
            except (ConnectionError, asyncio.TimeoutError):
                await ws.close(code=1001, message=b"operation delivery failed")
            except Exception:
                logging.getLogger(__name__).exception("Web operation failed")
                await ws.close(code=1011, message=b"operation failed")

        operation = None
        publisher = asyncio.create_task(publish())
        try:
            async for message in ws:
                if message.type != WSMsgType.TEXT:
                    if message.type == WSMsgType.ERROR:
                        break
                    continue
                request_id = None
                try:
                    value = json.loads(message.data)
                    if not isinstance(value, dict) or value.get("nonce") != nonce:
                        raise RequestError("浏览器会话校验失败")
                    if value.get("action") == "watch":
                        selected = value.get("device")
                        if not isinstance(selected, str) or len(selected) > 1024:
                            raise RequestError("设备订阅无效")
                        # Subscription changes display only; never calls a driver.
                        # Unknown/removed endpoints receive no details until present.
                        viewer.selected = selected
                        continue
                    request_id = value.get("request_id")
                    if operation is not None and not operation.done():
                        raise RequestError("执行通道忙，请等待上次操作完成后重新操作")
                    endpoint = value.get("device")
                    if not isinstance(endpoint, str) or len(endpoint) > 1024:
                        raise RequestError("设备端点无效")
                    future = commands.submit_key(
                        endpoint, store.operate, session, value
                    )
                    operation = asyncio.create_task(reply_operation(future, request_id))
                except (ValueError, TypeError, KeyError) as error:
                    await send(
                        {
                            "type": "result",
                            "request_id": request_id,
                            "ok": False,
                            "error": str(error),
                        }
                    )
        finally:
            # Remove display demand promptly; draining an in-flight command or
            # waiting for its Store lock must never block the event loop.
            publication.viewers.pop(session, None)
            publisher.cancel()
            with contextlib.suppress(
                asyncio.CancelledError, ConnectionError, asyncio.TimeoutError
            ):
                await publisher
            try:
                if operation is not None:
                    await asyncio.shield(operation)
            finally:
                await session_call(store.close_session, session)
                sockets.discard(ws)
        return ws

    async def websocket(request):
        nonlocal admitted
        # Bound even handshakes/session cleanup waiting for the Store lock.
        if not commands.accepting or admitted >= MAX_SESSIONS:
            raise web.HTTPServiceUnavailable(text="浏览器连接已满或服务正在关闭")
        admitted += 1
        try:
            return await connection(request)
        finally:
            admitted -= 1

    app = web.Application(middlewares=[headers], client_max_size=4096)

    async def model_guide(request):
        return web.FileResponse(
            share / "MODELS.md", headers={"Content-Type": "text/plain; charset=utf-8"}
        )

    app.router.add_get("/", index)
    app.router.add_get("/model-guide", model_guide)
    app.router.add_get("/ws", websocket)
    app.router.add_get("/api/models", model_settings)
    app.router.add_post("/api/models/refresh", refresh_models)
    app.router.add_post("/api/models/install", install_model)
    app.router.add_get("/models/{path:.*}", model_file)
    app.router.add_static(
        "/assets/", share / "static" / "assets", follow_symlinks=False
    )

    async def close_sockets(_app):
        commands.stop()
        installer.stopping.set()
        model_worker.stop()
        await asyncio.gather(
            *(
                socket.close(code=1001, message=b"server shutdown")
                for socket in list(sockets)
            )
        )

    app.on_shutdown.append(close_sockets)

    async def lifetime(_app):
        task = None
        try:
            if runtime is not None:
                await asyncio.to_thread(runtime.start)
            task = asyncio.create_task(publication.run())
            yield
        finally:
            commands.stop()
            try:
                if task is not None:
                    task.cancel()
                    with contextlib.suppress(asyncio.CancelledError):
                        await task  # Publication drains its single capture worker.
            finally:
                try:
                    await model_worker.close()
                    if installation is not None:
                        await installation
                    await commands.close()
                finally:
                    try:
                        await asyncio.to_thread(sessions.shutdown, wait=True)
                    finally:
                        if runtime is not None:
                            await asyncio.to_thread(runtime.close)

    app.cleanup_ctx.append(lifetime)
    return app
