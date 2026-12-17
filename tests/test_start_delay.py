from backend.config import ActorConfig
from backend.navigation_limits import start_delay_remaining


def test_start_delay_is_optional_bounded_and_measured_from_run_start():
    actor = ActorConfig(id='Rcar4', x=0., y=0.)
    assert actor.start_delay_s == 0.
    assert ActorConfig(**{**actor.model_dump(), 'start_delay_s': 12.5}).start_delay_s == 12.5
    assert start_delay_remaining(0., 12.5) == 12.5
    assert start_delay_remaining(12., 12.5) == .5
    assert start_delay_remaining(12.5, 12.5) == 0.
    assert start_delay_remaining(20., 12.5) == 0.
