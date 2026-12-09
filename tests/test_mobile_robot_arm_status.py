"""Ability /v2/status classification. No hardware and no network."""

from alab_control.mobile_robot_arm.mobile_robot_arm import MRAState, MobileRobotArm


def _arm(state: str, message: str = "") -> MobileRobotArm:
    arm = MobileRobotArm.__new__(MobileRobotArm)
    arm.request_status = lambda: {"state": state, "message": message, "current_program": {}}
    return arm


def test_transitional_states_are_running():
    for state in (
        "Stopping Execution",
        "Loading Program",
        "Pausing Execution",
        "Running",
        "Executing",
        "Finishing Execution",
    ):
        classified, message = _arm(state, "busy").get_state_and_message()
        assert classified is MRAState.RUNNING
        assert message == "busy"


def test_idle_states_stay_idle():
    for state in ("Idle", "Ready", "No Program"):
        classified, message = _arm(state).get_state_and_message()
        assert classified is MRAState.IDLE
        assert message == ""


def test_latched_errors_keep_the_controller_message():
    for state in ("Execution Error Active", "Entity Error Active", "Emergency Stop Active"):
        classified, message = _arm(state, "arm fault").get_state_and_message()
        assert classified is MRAState.ERROR
        assert message == "arm fault"


def test_attended_states_name_themselves():
    classified, message = _arm("Joystick Active").get_state_and_message()
    assert classified is MRAState.ERROR
    assert message == "Joystick Active"

    classified, message = _arm("Paused", "held by pendant").get_state_and_message()
    assert classified is MRAState.ERROR
    assert message == "Paused: held by pendant"


def test_unknown_state_is_an_error_that_names_the_state():
    classified, message = _arm("Not A Real State").get_state_and_message()
    assert classified is MRAState.ERROR
    assert "Not A Real State" in message


def test_stopping_execution_is_not_an_error():
    arm = _arm("Stopping Execution", "")
    assert arm.is_error() is False
    assert arm.is_running() is True
