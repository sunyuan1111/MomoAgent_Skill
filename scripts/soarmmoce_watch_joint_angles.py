#!/usr/bin/env python3
"""Continuously display current joint angles without sending motion commands."""

from __future__ import annotations

import argparse
import sys
import time
from typing import Dict

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

from soarmmoce_cli_common import cli_bool, print_error
from soarmmoce_sdk import JOINTS, MULTI_TURN_JOINTS, SoArmMoceController, ValidationError, _load_calibration


def _build_read_only_bus(arm: SoArmMoceController) -> FeetechMotorsBus:
    calib = _load_calibration(arm.config.robot_id, arm.config.calib_dir)
    return FeetechMotorsBus(
        port=arm.config.port,
        motors={
            "shoulder_pan": Motor(1, "sts3215", MotorNormMode.DEGREES),
            "shoulder_lift": Motor(2, "sts3215", MotorNormMode.DEGREES),
            "elbow_flex": Motor(3, "sts3215", MotorNormMode.DEGREES),
            "wrist_flex": Motor(4, "sts3215", MotorNormMode.DEGREES),
            "wrist_roll": Motor(5, "sts3215", MotorNormMode.DEGREES),
        },
        calibration=calib,
    )


def _prime_multi_turn_state_for_read_only(arm: SoArmMoceController, raw_map: Dict[str, float]) -> None:
    raw_mod_by_joint = {
        name: arm._normalize_raw_mod(float(raw_map[name]))
        for name in MULTI_TURN_JOINTS
        if name in raw_map
    }
    persisted_session = arm._load_persisted_multi_turn_session()
    if persisted_session:
        restored: Dict[str, Dict[str, float]] = {}
        zero_raw_mod: Dict[str, float] = {}
        for name, raw_mod in raw_mod_by_joint.items():
            prior = persisted_session["joints"].get(name)
            if not isinstance(prior, dict):
                restored = {}
                break
            delta = arm._raw_mod_delta(raw_mod, float(prior["last_raw_mod"]))
            restored[name] = {
                "last_raw_mod": float(raw_mod),
                "continuous_raw": float(prior["continuous_raw"]) + float(delta),
            }
            zero_raw_mod[name] = arm._normalize_raw_mod(float(prior["zero_raw_mod"]))
        if restored:
            arm._multi_turn_state = restored
            arm._multi_turn_zero_raw_mod = zero_raw_mod
            return

    arm._multi_turn_state = {}
    arm._multi_turn_zero_raw_mod = {}
    for name, raw_mod in raw_mod_by_joint.items():
        home_raw = arm._multi_turn_home_wrapped_raw(name)
        arm._multi_turn_state[name] = {
            "last_raw_mod": float(raw_mod),
            "continuous_raw": float(arm._raw_mod_delta(raw_mod, home_raw)),
        }
        arm._multi_turn_zero_raw_mod[name] = float(home_raw)


def _read_joint_state_read_only(arm: SoArmMoceController, bus: FeetechMotorsBus) -> Dict[str, float]:
    raw_map = arm._read_present_position_raw_map(bus)
    if not arm._multi_turn_state:
        _prime_multi_turn_state_for_read_only(arm, raw_map)

    joint_state: Dict[str, float] = {}
    for joint_name in JOINTS:
        raw_value = float(raw_map[joint_name])
        if joint_name in MULTI_TURN_JOINTS:
            joint_state[joint_name] = arm._multi_turn_raw_to_joint_deg(joint_name, raw_value)
        else:
            joint_state[joint_name] = arm._single_turn_present_raw_to_joint_deg(joint_name, raw_value)
    return joint_state


def _format_joint_lines(joint_state: Dict[str, float]) -> str:
    return "\n".join(f"{joint_name} {float(joint_state[joint_name]):+.2f}" for joint_name in JOINTS)


def watch_joint_angles(*, interval_sec: float, once: bool) -> None:
    if float(interval_sec) <= 0.0:
        raise ValidationError("--interval-sec must be > 0")

    arm = SoArmMoceController()
    bus = _build_read_only_bus(arm)
    try:
        bus.connect()
        while True:
            joint_state = _read_joint_state_read_only(arm, bus)
            output = _format_joint_lines(joint_state)
            if sys.stdout.isatty():
                sys.stdout.write("\x1b[2J\x1b[H")
            sys.stdout.write(output + "\n")
            sys.stdout.flush()
            if bool(once):
                return
            time.sleep(float(interval_sec))
    finally:
        try:
            if bus.is_connected:
                bus.disconnect(disable_torque=False)
        finally:
            arm.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Continuously display current joint angles without moving the arm")
    parser.add_argument("--interval-sec", type=float, default=0.1)
    parser.add_argument("--once", type=cli_bool, default=False)
    args = parser.parse_args()

    try:
        watch_joint_angles(
            interval_sec=float(args.interval_sec),
            once=bool(args.once),
        )
    except KeyboardInterrupt:
        return
    except Exception as exc:
        print_error(exc)


if __name__ == "__main__":
    main()
