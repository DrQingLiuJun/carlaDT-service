"""Cooperative cancellation shared by the worker and its route searches."""
from contextlib import contextmanager
from threading import local


class PlanningCancelled(RuntimeError):
    pass


_state = local()


@contextmanager
def cancellation_scope(check):
    previous = getattr(_state, 'check', None)
    _state.check = check
    try:
        yield
    finally:
        _state.check = previous


def check_cancelled():
    check = getattr(_state, 'check', None)
    if check is not None and check():
        raise PlanningCancelled('轨迹规划已取消')
