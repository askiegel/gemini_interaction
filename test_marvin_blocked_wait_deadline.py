"""Offline deadline crossings in the real stationary recovery wait loop."""
import math
import socket
import time

import pytest

from test_find_marvin_closed_loop import motions
from test_marvin_blocked_wait import wait_bundle
from test_marvin_continuous_lidar_recovery import wait_case


@pytest.fixture(autouse=True)
def offline_only(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("Deadline tests cannot access network or services")
    monkeypatch.setattr(socket, "socket", forbidden)
    monkeypatch.setattr("subprocess.Popen", forbidden)


def strict_sleeper(monkeypatch, clock):
    sleeps = []

    def sleep(seconds):
        # The older fake sleeper clamps negatives, hiding the live exception.
        if not math.isfinite(seconds) or seconds < 0:
            raise ValueError("sleep length must be non-negative")
        assert seconds > 0, "Zero sleeps must not busy-spin"
        sleeps.append(seconds)
        assert len(sleeps) <= 64, "Stationary recovery must stay bounded"
        clock[0] += max(1, round(seconds * 1e9))

    monkeypatch.setattr("runtime.time.sleep", sleep)
    return sleeps


@pytest.mark.parametrize("guard_elapsed_ns", [500_000_001, 500_000_000, 499_999_999])
def test_guard_crosses_deadline_or_leaves_one_nanosecond(
        tmp_path, monkeypatch, guard_elapsed_ns):
    bundle, _, diagnostics, history, _, execute = wait_bundle(tmp_path, monkeypatch)
    runtime, _, _, events, clock = bundle
    runtime.MARVIN_BLOCKED_WAIT_MAX_SECONDS = .5
    sleeps = strict_sleeper(monkeypatch, clock)
    guard_calls = 0

    def guard():
        nonlocal guard_calls
        guard_calls += 1
        if guard_calls == 3:
            # After the loop's clock check, as a slow stationary STOP check can.
            clock[0] += guard_elapsed_ns
        assert guard_calls <= 8
        return True

    result = execute(guard)
    assert result["reason"] == "find_marvin_blocked_wait_exhausted"
    assert not result["ok"] and not diagnostics["blocked_wait_active"]
    assert diagnostics["blocked_wait_total_seconds"] == pytest.approx(
        max(.5, guard_elapsed_ns / 1e9))
    assert diagnostics["blocked_wait_recheck_count"] == 0
    assert len(sleeps) == (1 if guard_elapsed_ns < 500_000_000 else 0)
    if sleeps:
        assert sleeps[0] == pytest.approx(1e-9, abs=1e-14)
    assert not motions(events) and "observe" not in events and history == []


def test_deadline_crosses_between_clock_reads(tmp_path, monkeypatch):
    bundle, _, diagnostics, _, _, execute = wait_bundle(tmp_path, monkeypatch)
    runtime, _, _, events, clock = bundle
    runtime.MARVIN_BLOCKED_WAIT_MAX_SECONDS = .5
    sleeps = strict_sleeper(monkeypatch, clock)
    calls = 0
    cross_next_clock = False
    monotonic = time.monotonic

    def guard():
        nonlocal calls, cross_next_clock
        calls += 1
        cross_next_clock = calls == 3
        assert calls < 8
        return True

    def crossing_clock():
        nonlocal cross_next_clock
        if cross_next_clock:
            cross_next_clock = False
            clock[0] += 500_000_001
        return monotonic()

    monkeypatch.setattr("runtime.time.monotonic", crossing_clock)
    assert execute(guard)["reason"] == "find_marvin_blocked_wait_exhausted"
    assert sleeps == [] and not motions(events)
    assert diagnostics["blocked_wait_recheck_count"] == 0


def test_expired_budget_never_sleeps_or_rechecks(tmp_path, monkeypatch):
    bundle, _, diagnostics, _, _, execute = wait_bundle(tmp_path, monkeypatch)
    diagnostics["blocked_wait_total_seconds"] = bundle[0].MARVIN_BLOCKED_WAIT_MAX_SECONDS
    sleeps = strict_sleeper(monkeypatch, bundle[4])
    assert execute()["reason"] == "find_marvin_blocked_wait_exhausted"
    assert sleeps == [] and diagnostics["blocked_wait_recheck_count"] == 0
    assert not motions(bundle[3])


@pytest.mark.parametrize("invalid_clock", [math.nan, math.inf, -math.inf])
def test_nonfinite_sleep_remainder_is_never_passed_to_sleep(
        tmp_path, monkeypatch, invalid_clock):
    bundle, _, _, _, _, execute = wait_bundle(tmp_path, monkeypatch)
    runtime, _, _, events, clock = bundle
    runtime.MARVIN_BLOCKED_WAIT_MAX_SECONDS = .5
    sleeps = strict_sleeper(monkeypatch, clock)
    calls = 0
    invalidate_next_clock = False
    monotonic = time.monotonic

    def guard():
        nonlocal calls, invalidate_next_clock
        calls += 1
        invalidate_next_clock = calls == 3
        assert calls < 8
        return True

    def invalid_sleep_clock():
        nonlocal invalidate_next_clock
        if invalidate_next_clock:
            invalidate_next_clock = False
            clock[0] += 500_000_000
            return invalid_clock
        return monotonic()

    monkeypatch.setattr("runtime.time.monotonic", invalid_sleep_clock)
    assert execute(guard)["reason"] == "find_marvin_blocked_wait_exhausted"
    assert sleeps == [] and not motions(events)


def test_deadline_crossing_does_not_override_cancellation(tmp_path, monkeypatch):
    bundle, _, _, _, _, execute = wait_bundle(tmp_path, monkeypatch)
    bundle[0].MARVIN_BLOCKED_WAIT_MAX_SECONDS = .5
    sleeps = strict_sleeper(monkeypatch, bundle[4])
    calls = 0

    def guard():
        nonlocal calls
        calls += 1
        if calls == 3:
            bundle[4][0] += 500_000_001
        return calls < 4

    assert execute(guard)["reason"] == "find_marvin_mission_preempted"
    assert sleeps == [] and not motions(bundle[3])


@pytest.mark.parametrize("sensing", ["fresh", "cached", "stale"])
def test_native_recovery_still_requires_fresh_advancing_scan(
        tmp_path, monkeypatch, sensing):
    bundle, flags, diagnostics, history, execute = wait_case(
        tmp_path, monkeypatch, clear_after=0., frozen=sensing == "cached",
        fault="stale" if sensing == "stale" else None)
    bundle[0].MARVIN_BLOCKED_WAIT_MAX_SECONDS = .7
    sleeps = strict_sleeper(monkeypatch, bundle[4])
    outcome = execute()
    if sensing == "fresh":
        assert outcome["ok"]
        assert outcome["reason"] == "find_marvin_protected_envelope_cleared"
        assert history[-1]["bridge_scan_identity"]["acquisition_sequence"] > 10
        assert history[-1]["bridge_scan_identity"]["source_stamp_ns"] > 100
        assert diagnostics["blocked_wait_total_seconds"] == pytest.approx(.5)
    else:
        assert not outcome["ok"]
        assert outcome["reason"] == ("find_marvin_blocked_wait_exhausted"
            if sensing == "cached" else "find_marvin_new_lidar_evidence_timeout")
        assert diagnostics["blocked_wait_total_seconds"] == pytest.approx(.7)
        assert diagnostics["blocked_wait_recheck_count"] == (1 if sensing == "cached" else 0)
        assert all(not row["protected_envelope_clear"] for row in history)
        assert flags["observed"]
    assert sum(sleeps) <= .7 + 1e-9
    assert not motions(bundle[3]) and "observe" not in bundle[3]


def test_native_stop_uncertainty_at_deadline_cannot_release_recovery(tmp_path, monkeypatch):
    bundle, flags, _, _, execute = wait_case(tmp_path, monkeypatch, clear_after=0.)
    bundle[0].MARVIN_BLOCKED_WAIT_MAX_SECONDS = .5
    sleeps = strict_sleeper(monkeypatch, bundle[4])
    calls = 0

    def guard():
        nonlocal calls
        calls += 1
        if calls == 3:
            bundle[4][0] += 500_000_001
            flags["fault"] = "nonzero"
        return True

    outcome = execute(guard)
    assert not outcome["ok"]
    assert outcome["reason"] == "find_marvin_interruption_stationary_unverified"
    assert sleeps == [] and not motions(bundle[3])
