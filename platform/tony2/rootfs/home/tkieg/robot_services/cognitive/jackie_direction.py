"""Jackie's informational USB DoA source; no command or motion interfaces."""
import json
from pathlib import Path

from respeaker_direction import Calibration, DirectionDisplay, DirectionSession, JACKIE_SERIAL

CALIBRATION_FILE = Path(__file__).with_name('jackie_audio_calibration.json')


def load_calibration():
    if CALIBRATION_FILE.exists():
        evidence = json.loads(CALIBRATION_FILE.read_text())
        if (evidence['robot_id'] != 'jackie' or evidence['serial'] != JACKIE_SERIAL
                or evidence['reference'] != 'Mayday speaker directly in front; both robots stationary'
                or evidence['voice_samples'] < 10 or evidence.get('orientation_confirmed') is not True):
            raise ValueError('Jackie calibration identity/evidence mismatch')
        return Calibration(evidence['front_raw_degrees'], evidence['clockwise_sign'])
    return None


def make_display():
    calibration = load_calibration()
    session = DirectionSession(robot_id='jackie')
    display = DirectionDisplay(lambda: dict(generation=0, active=False), reader=session.query,
                               robot_id='jackie', calibration=calibration, device_serial=JACKIE_SERIAL)
    display._session = session
    return display


def update_calibration(display):
    if display.calibration is None:
        calibration = load_calibration()
        if calibration is not None:
            with display._lock:
                display.calibration = calibration
                display._clear('connecting')
