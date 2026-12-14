"""Give a six-joint ACT policy a separate keyboard channel for the mobile base."""

from contextlib import ExitStack


def attach_keyboard_base(stack, robot, stop_requested, *, keyboard_factory=None):
    """Install a provider and a final dispatch guard for an arm-only client."""
    if keyboard_factory is None:
        from lerobot.teleoperators.keyboard import KeyboardTeleop, KeyboardTeleopConfig

        class BaseKeyboard(KeyboardTeleop):
            # The independent control listener owns Esc and graceful shutdown.
            def _on_release(self, key):
                self.event_queue.put((getattr(key, "char", key), False))

        keyboard_factory = lambda: BaseKeyboard(KeyboardTeleopConfig())

    keyboard = keyboard_factory()
    stack.callback(lambda: keyboard.disconnect() if keyboard.is_connected else None)
    keyboard.connect()

    def base_action():
        pressed = keyboard.get_action() if keyboard.is_connected else ()
        return robot._from_keyboard_to_base_action(pressed)

    if keyboard.is_connected:
        print("Keyboard base: W/S/A/D/Z/X; tap +/- to change speed", flush=True)
    else:
        print("Keyboard base input unavailable; base stays at zero", flush=True)
    robot.set_base_action_provider(base_action, stop_requested=stop_requested)
    stack.callback(robot.set_base_action_provider, None)


def run_policy_with_keyboard(context, strategy, shutdown_event, *, keyboard_factory=None, listener_factory=None):
    wrapper = context.hardware.robot_wrapper
    robot = wrapper.inner
    if listener_factory is None:
        from lerobot.utils.keyboard_input import create_key_listener
        listener_factory = create_key_listener

    def on_key(name):
        if name.lower() in ("q", "esc"):
            shutdown_event.set()

    failure = None
    started = False
    try:
        with ExitStack() as stack:
            try:
                listener = listener_factory(on_key, controls_help="Q/Esc stops ACT")
                if listener is not None:
                    stack.callback(listener.stop)
                if not shutdown_event.is_set():
                    attach_keyboard_base(stack, robot, shutdown_event.is_set, keyboard_factory=keyboard_factory)
                if not shutdown_event.is_set():
                    strategy.setup(context)
                if not shutdown_event.is_set():
                    started = True
                    strategy.run(context)
            except BaseException as error:
                failure = error
                raise
            finally:
                shutdown_event.set()
                try:
                    wrapper.stop_base()
                except Exception as stop_error:
                    if failure is None:
                        raise
                    failure.add_note(f"Motion stop also failed: {stop_error}")
    finally:
        # The base stop runs while the learned-action guard is still active.
        # Any configured homing runs after keyboard/provider removal, with base zero.
        if not started:
            context.runtime.cfg.return_to_initial_position = False
        strategy.teardown(context)
