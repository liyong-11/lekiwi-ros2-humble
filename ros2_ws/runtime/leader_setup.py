"""Prepare passive position feedback and restore temporary motor settings."""

from contextlib import ExitStack, contextmanager

GAIN_REGISTERS = ("P_Coefficient", "I_Coefficient", "D_Coefficient")
POSITION_MODE = 0  # Feetech STS3215 operating mode.


def enable_passive_feedback(bus, motors, *, p_gain=0):
    """Keep the position registers live. Return a torque-off settings restore."""
    names = list(motors)
    saved_gains = {
        (register, name): bus.read(register, name, normalize=False)
        for name in names
        for register in GAIN_REGISTERS
    }
    changed_modes = {
        name: mode
        for name in names
        if (mode := bus.read("Operating_Mode", name, normalize=False)) != POSITION_MODE
    }
    restored = False

    def restore():
        nonlocal restored
        if restored:
            return
        # Do not restore a positive gain or change a mode on a motor we could not disable.
        bus.disable_torque(names, num_retry=5)
        with ExitStack() as writes:
            for (register, name), value in saved_gains.items():
                writes.callback(bus.write, register, name, value, normalize=False)
            for name, mode in changed_modes.items():
                writes.callback(bus.write, "Operating_Mode", name, mode, normalize=False)
        restored = True

    try:
        bus.disable_torque(names, num_retry=5)
        for name in changed_modes:
            bus.write("Operating_Mode", name, POSITION_MODE, normalize=False)
        for register, name in saved_gains:
            value = p_gain if register == "P_Coefficient" else 0
            bus.write(register, name, value, normalize=False)
            if bus.read(register, name, normalize=False) != value:
                raise RuntimeError(f"{name} did not accept {register}={value}")
        if p_gain:
            current = bus.sync_read("Present_Position", names, normalize=False)
            bus.sync_write("Goal_Position", current, normalize=False)
        bus.enable_torque(names)
    except BaseException as error:
        try:
            restore()
        except BaseException as cleanup_error:
            error.add_note(f"Could not restore passive feedback settings: {cleanup_error}")
        raise
    return restore


def configure_leader_for_teleop(leader, cfg):
    """Set up an already bus-connected leader. Return its teardown callback."""
    if not leader.is_calibrated:
        raise ValueError("主臂标定缺失或不匹配，请先标定主臂。")
    if not cfg.get("leader_zero_gain", True):
        leader.bus.disable_torque(num_retry=5)
        return lambda: None
    return enable_passive_feedback(leader.bus, leader.bus.motors)


@contextmanager
def connected_leader(leader, cfg):
    """Open the leader bus and apply the passive position configuration."""
    with ExitStack() as stack:
        stack.callback(leader.bus.disconnect, disable_torque=False)
        leader.bus.connect()
        stack.callback(configure_leader_for_teleop(leader, cfg))
        yield leader
