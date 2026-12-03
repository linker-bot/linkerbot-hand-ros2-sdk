import asyncio
import threading

import pytest
from linkerbot_hand_gui.store import RequestError
from linkerbot_hand_gui.worker import Worker


async def test_cancelled_waiter_does_not_admit_or_replay_another_call():
    worker = Worker("hand-web-test")
    entered, release = threading.Event(), threading.Event()
    calls = []

    def blocked():
        calls.append(1)
        entered.set()
        assert release.wait(3)
        return 42

    async def wait():
        return await asyncio.shield(worker.submit(blocked))

    waiter = asyncio.create_task(wait())
    closing = None
    try:
        assert await asyncio.to_thread(entered.wait, 1)
        waiter.cancel()
        with pytest.raises(asyncio.CancelledError):
            await waiter
        with pytest.raises(RequestError, match="忙"):
            worker.submit(lambda: calls.append(2))
        closing = asyncio.create_task(worker.close())
        await asyncio.sleep(0.02)
        assert not closing.done()
        with pytest.raises(RequestError, match="关闭"):
            worker.submit(lambda: calls.append(3))
    finally:
        release.set()
        await worker.close() if closing is None else await closing
    assert calls == [1]
    assert not any(t.name.startswith("hand-web-test") for t in threading.enumerate())


async def test_worker_failure_releases_capacity():
    worker = Worker("hand-web-test")
    try:

        def fail():
            raise ValueError("failed once")

        with pytest.raises(ValueError, match="failed once"):
            await asyncio.shield(worker.submit(fail))
        assert await asyncio.shield(worker.submit(lambda: 42)) == 42
    finally:
        await worker.close()


async def test_keyed_workers_run_independently_but_have_no_unbounded_queue():
    worker = Worker("hand-web-test", capacity=2)
    release = threading.Event()
    entered = [threading.Event(), threading.Event()]
    calls = []

    def blocked(index):
        entered[index].set()
        assert release.wait(3)
        calls.append(index)

    try:
        futures = [
            worker.submit_key(key, blocked, i) for i, key in enumerate(("a", "b"))
        ]
        assert all(
            await asyncio.gather(*[asyncio.to_thread(e.wait, 1) for e in entered])
        )
        for key in ("a", "b", "c"):
            with pytest.raises(RequestError, match="忙"):
                worker.submit_key(key, lambda: calls.append(9))
        closing = asyncio.create_task(worker.close())
        await asyncio.sleep(0.01)
        assert not closing.done()
        release.set()
        await closing
        await asyncio.gather(*futures)
        assert sorted(calls) == [0, 1]
    finally:
        release.set()
        await worker.close()
