"""Event-loop-owned bounded execution of synchronous backend work."""

from __future__ import annotations

import asyncio
import logging
from concurrent.futures import ThreadPoolExecutor
from functools import partial

from .store import RequestError


class Worker:
    """One active call per key, bounded total calls, explicit drain before shutdown.

    Cancelling an await does not cancel a synchronous call or release admission.
    Only submit/stop/close and future callbacks run on the owning event loop.
    """

    def __init__(self, name: str, capacity: int = 1):
        self.executor = ThreadPoolExecutor(
            max_workers=capacity, thread_name_prefix=name
        )
        self.capacity = capacity
        self.pending: dict[object, asyncio.Future] = {}
        self.accepting = True

    def submit(self, function, *args):
        return self.submit_key(None, function, *args)

    def submit_key(self, key, function, *args):
        if not self.accepting:
            raise RequestError("服务正在关闭，不再接收操作")
        pending = {k: f for k, f in self.pending.items() if not f.done()}
        if key in pending or len(pending) >= self.capacity:
            raise RequestError("执行通道忙，请等待上次操作完成后重新操作")
        future = asyncio.get_running_loop().run_in_executor(
            self.executor, partial(function, *args)
        )
        self.pending[key] = future

        def completed(done):
            # Retrieve errors even when the requester disconnects/cancels.
            if not done.cancelled():
                done.exception()
            if self.pending.get(key) is done:
                self.pending.pop(key, None)

        future.add_done_callback(completed)
        return future

    def stop(self):
        self.accepting = False

    async def close(self):
        self.stop()
        try:
            for future in list(self.pending.values()):
                try:
                    await asyncio.shield(future)
                except Exception:
                    logging.getLogger(__name__).exception(
                        "Worker failed while draining"
                    )
        finally:
            # A call cannot be killed safely. Join before any backend is closed.
            await asyncio.to_thread(self.executor.shutdown, wait=True)
