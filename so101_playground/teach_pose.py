"""Interactive teach mode: unlock arm, hand-place, re-lock, then log pose.

Workflow:
1. Wait for SPACE to unlock the hardware (set ros2_control hardware inactive).
2. User physically moves the arm by hand.
3. Wait for SPACE again to re-lock (set hardware active).
4. Log joints + EE pose using the same output path as ``so101_log_state``.
"""

from __future__ import annotations

import argparse
import sys
import termios
import tty
from collections.abc import Sequence

import rclpy
from controller_manager_msgs.srv import (
    ListControllers,
    ListHardwareComponents,
    SetHardwareComponentState,
    SwitchController,
)
from lifecycle_msgs.msg import State
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from so101_playground.log_state import log_current_state
from so101_playground.targets import CONFIG


DEFAULT_SERVICE_TIMEOUT_SEC = 10.0


def _default_controller_manager() -> str:
    parts = [part for part in CONFIG.joint_states_topic.split("/") if part]
    if not parts:
        return "/controller_manager"
    return f"/{parts[0]}/controller_manager"


def _parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="so101_teach_pose",
        description=(
            "Interactive teach flow for the physical arm: press SPACE to unlock "
            "(torque off), move the arm by hand, press SPACE to re-lock "
            "(torque on), then log joint states and EE pose."
        ),
    )
    parser.add_argument(
        "--controller-manager",
        default=_default_controller_manager(),
        metavar="NAME",
        help=(
            "Controller manager namespace root. Services are resolved as "
            "'<NAME>/list_hardware_components' and "
            "'<NAME>/set_hardware_component_state'."
        ),
    )
    parser.add_argument(
        "--hardware-component",
        default="",
        metavar="COMPONENT",
        help=(
            "Exact hardware component name to toggle. If omitted, the command "
            "auto-selects the active Feetech component."
        ),
    )
    return parser.parse_args(argv)


def _wait_for_space(prompt: str) -> None:
    """Block until the user presses SPACE in a TTY."""
    if not sys.stdin.isatty():
        raise RuntimeError("Interactive mode requires a TTY on stdin.")
    print(prompt, flush=True)
    fd = sys.stdin.fileno()
    original_settings = termios.tcgetattr(fd)
    ignored_key_hint_printed = False
    try:
        tty.setraw(fd)
        while True:
            key = sys.stdin.read(1)
            if key == " ":
                print("", flush=True)
                return
            if key in ("\x03", "\x04"):
                raise KeyboardInterrupt
            if not ignored_key_hint_printed:
                print(
                    "\n(Waiting for SPACE. Ctrl-C cancels.)",
                    flush=True,
                )
                ignored_key_hint_printed = True
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, original_settings)


def _wait_for_service(node: Node, client, service_name: str) -> None:
    if not client.wait_for_service(timeout_sec=DEFAULT_SERVICE_TIMEOUT_SEC):
        raise TimeoutError(
            f"Service '{service_name}' not available within "
            f"{DEFAULT_SERVICE_TIMEOUT_SEC:.1f}s"
        )


def _call_service(node: Node, client, request, service_name: str):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=DEFAULT_SERVICE_TIMEOUT_SEC)
    if not future.done():
        raise TimeoutError(
            f"Timed out waiting for response from '{service_name}' "
            f"({DEFAULT_SERVICE_TIMEOUT_SEC:.1f}s)"
        )
    exception = future.exception()
    if exception is not None:
        raise RuntimeError(f"Service '{service_name}' failed: {exception}")
    response = future.result()
    if response is None:
        raise RuntimeError(f"Service '{service_name}' returned no response")
    return response


def _component_details(component) -> str:
    plugin = component.plugin_name or "?"
    state = component.state.label or str(component.state.id)
    return (
        f"name='{component.name}', state='{state}', plugin='{plugin}', "
        f"command_interfaces={len(component.command_interfaces)}"
    )


def _choose_component(
    components: Sequence,
    requested_name: str,
) -> object:
    if requested_name:
        matches = [component for component in components if component.name == requested_name]
        if len(matches) == 1:
            return matches[0]
        available = ", ".join(component.name for component in components) or "(none)"
        raise RuntimeError(
            f"Hardware component '{requested_name}' not found. "
            f"Available components: {available}"
        )

    active = [component for component in components if component.state.id == State.PRIMARY_STATE_ACTIVE]
    feetech_active = [
        component
        for component in active
        if "feetech" in (component.plugin_name or "").lower()
        or "feetech" in (component.class_type or "").lower()
    ]
    if len(feetech_active) == 1:
        return feetech_active[0]
    if len(feetech_active) > 1:
        names = ", ".join(component.name for component in feetech_active)
        raise RuntimeError(
            "Multiple active Feetech hardware components found. "
            f"Pass --hardware-component explicitly. Candidates: {names}"
        )

    commandable_active = [
        component for component in active if len(component.command_interfaces) > 0
    ]
    if len(commandable_active) == 1:
        return commandable_active[0]
    if len(commandable_active) > 1:
        names = ", ".join(component.name for component in commandable_active)
        raise RuntimeError(
            "Multiple active command-capable hardware components found. "
            f"Pass --hardware-component explicitly. Candidates: {names}"
        )

    if len(components) == 1:
        return components[0]

    names = ", ".join(component.name for component in components) or "(none)"
    raise RuntimeError(
        "Could not auto-select a hardware component. "
        f"Pass --hardware-component explicitly. Candidates: {names}"
    )


def _set_hardware_state(
    node: Node,
    set_state_client,
    service_name: str,
    component_name: str,
    target_id: int,
    target_label: str,
) -> State:
    request = SetHardwareComponentState.Request()
    request.name = component_name
    request.target_state.id = target_id
    request.target_state.label = target_label
    response = _call_service(node, set_state_client, request, service_name)
    if not response.ok:
        state = response.state.label or str(response.state.id)
        raise RuntimeError(
            f"Failed to set hardware component '{component_name}' to "
            f"'{target_label}'. Current state is '{state}'."
        )
    return response.state


def _list_controllers(node: Node, list_controllers_client, service_name: str):
    response = _call_service(
        node,
        list_controllers_client,
        ListControllers.Request(),
        service_name,
    )
    return response.controller


def _switch_controllers(
    node: Node,
    switch_client,
    service_name: str,
    *,
    activate: Sequence[str],
    deactivate: Sequence[str],
) -> None:
    request = SwitchController.Request()
    request.activate_controllers = list(activate)
    request.deactivate_controllers = list(deactivate)
    request.strictness = SwitchController.Request.STRICT
    request.activate_asap = True
    request.timeout.sec = int(DEFAULT_SERVICE_TIMEOUT_SEC)
    request.timeout.nanosec = 0
    response = _call_service(node, switch_client, request, service_name)
    if not response.ok:
        raise RuntimeError(
            f"Controller switch failed on '{service_name}': {response.message}"
        )


def _active_command_controllers(controllers: Sequence) -> list[str]:
    return [
        controller.name
        for controller in controllers
        if controller.state == "active" and len(controller.required_command_interfaces) > 0
    ]


def main() -> None:
    rclpy.init()
    args = _parse_args(remove_ros_args(sys.argv)[1:])

    node = Node("so101_teach_pose")
    log = node.get_logger()
    exit_code = 0

    controller_manager = args.controller_manager.rstrip("/")
    list_service = f"{controller_manager}/list_hardware_components"
    set_state_service = f"{controller_manager}/set_hardware_component_state"
    list_controllers_service = f"{controller_manager}/list_controllers"
    switch_controller_service = f"{controller_manager}/switch_controller"

    list_client = node.create_client(ListHardwareComponents, list_service)
    set_state_client = node.create_client(SetHardwareComponentState, set_state_service)
    list_controllers_client = node.create_client(
        ListControllers, list_controllers_service
    )
    switch_controller_client = node.create_client(
        SwitchController, switch_controller_service
    )

    paused_controllers: list[str] = []
    hardware_unlocked = False
    try:
        log.info(
            f"controller_manager='{controller_manager}', "
            f"list_service='{list_service}', set_state_service='{set_state_service}'"
        )
        _wait_for_service(node, list_client, list_service)
        _wait_for_service(node, set_state_client, set_state_service)
        _wait_for_service(node, list_controllers_client, list_controllers_service)
        _wait_for_service(node, switch_controller_client, switch_controller_service)

        components_response = _call_service(
            node,
            list_client,
            ListHardwareComponents.Request(),
            list_service,
        )
        component = _choose_component(
            components_response.component, args.hardware_component
        )
        log.info(f"Selected hardware component: {_component_details(component)}")

        _wait_for_space("Press SPACE to unlock the arm (torque OFF) ...")
        controllers = _list_controllers(
            node, list_controllers_client, list_controllers_service
        )
        paused_controllers = _active_command_controllers(controllers)
        if paused_controllers:
            log.info(
                "Temporarily deactivating command controllers to prevent "
                f"snap-back on relock: {', '.join(paused_controllers)}"
            )
            _switch_controllers(
                node,
                switch_controller_client,
                switch_controller_service,
                activate=[],
                deactivate=paused_controllers,
            )
        else:
            log.info("No active command controllers to pause before unlock.")

        unlocked_state = _set_hardware_state(
            node,
            set_state_client,
            set_state_service,
            component.name,
            State.PRIMARY_STATE_INACTIVE,
            "inactive",
        )
        hardware_unlocked = True
        log.info(
            f"Arm unlocked (component '{component.name}' is now "
            f"'{unlocked_state.label or unlocked_state.id}'). Move it by hand."
        )

        try:
            _wait_for_space("Press SPACE again to re-lock the arm (torque ON) ...")
        except KeyboardInterrupt:
            log.warn("Interrupted while unlocked; restoring lock state before exit.")
            raise

        locked_state = _set_hardware_state(
            node,
            set_state_client,
            set_state_service,
            component.name,
            State.PRIMARY_STATE_ACTIVE,
            "active",
        )
        hardware_unlocked = False
        log.info(
            f"Arm re-locked (component '{component.name}' is now "
            f"'{locked_state.label or locked_state.id}')."
        )
        if paused_controllers:
            log.info(
                "Re-activating previously paused command controllers: "
                f"{', '.join(paused_controllers)}"
            )
            _switch_controllers(
                node,
                switch_controller_client,
                switch_controller_service,
                activate=paused_controllers,
                deactivate=[],
            )
            paused_controllers = []

        log.info("Logging current robot state after teach pose ...")
        log_current_state(node)
    except KeyboardInterrupt:
        log.warn("Cancelled by user.")
        exit_code = 130
    except Exception as exc:
        log.error(str(exc))
        exit_code = 1
    finally:
        if "component" in locals() and hardware_unlocked:
            try:
                log.warn(
                    "Recovering from error/interrupt: re-locking hardware component."
                )
                _set_hardware_state(
                    node,
                    set_state_client,
                    set_state_service,
                    component.name,
                    State.PRIMARY_STATE_ACTIVE,
                    "active",
                )
            except Exception as relock_exc:
                log.error(f"Failed to re-lock hardware during recovery: {relock_exc}")
        if paused_controllers:
            try:
                log.warn(
                    "Recovering from error/interrupt: re-activating paused controllers."
                )
                _switch_controllers(
                    node,
                    switch_controller_client,
                    switch_controller_service,
                    activate=paused_controllers,
                    deactivate=[],
                )
            except Exception as restore_exc:
                log.error(
                    f"Failed to re-activate paused controllers during recovery: "
                    f"{restore_exc}"
                )
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(exit_code)


if __name__ == "__main__":
    main()
