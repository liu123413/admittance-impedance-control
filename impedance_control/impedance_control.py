#!/usr/bin/env python3
"""
impedance_control.py — Pure Impedance Controller (Algorithm Only)

Zero hardware dependencies.  Importable by any runner (real HW, simulation,
unit test) without pulling in CAN or python-can.

Physical law:
    τ_cmd = K_imp * (θ_target - θ) + B_imp * (θ_des - θ_dot)

  - K_imp * pos_err : virtual spring — position error creates a restoring torque
  - B_imp * vel_err : virtual damper — velocity error dissipates kinetic energy
  - τ_cmd is clamped to [-max_torque, +max_torque] for safety

This differs from admittance controllers in that:
  - There is NO internal state (no δθ, no δθ̇).
  - Torque is a pure algebraic function of instantaneous position/velocity error.
  - The motor driver receives Kp=0, Kd=0, t_ff=τ_cmd (pure torque mode).
"""

from __future__ import annotations
from dataclasses import dataclass


@dataclass
class ImpedanceParams:
    """Pure impedance control parameters.

    Physical law:
        τ_cmd = K_imp * (θ_target - θ) + B_imp * (θ_des - θ_dot)

    All parameters are in SI-derived units.
    """

    k_imp:      float = 2.0    # [N·m/rad]     virtual stiffness
    b_imp:      float = 0.15   # [N·m·s/rad]   virtual damping
    max_torque: float = 3.0    # [N·m]          safety clamp on output torque


class ImpedanceController:
    """Pure impedance controller — computes torque directly from position error.

    Unlike admittance controllers, this has NO internal state (δθ, δθ̇).
    The torque command is a pure algebraic function of the instantaneous
    position/velocity error — no integration, no virtual displacement.

    Usage::

        params = ImpedanceParams()
        params.k_imp = 2.0       # stiffness [N·m/rad]
        params.b_imp = 0.15      # damping   [N·m·s/rad]
        params.max_torque = 3.0  # safety clamp [N·m]

        ctrl = ImpedanceController(params)

        # In 500 Hz loop:
        tau_cmd = ctrl.update(current_pos, current_vel, target_pos)
        motor.send_torque_command(tau_cmd)    # kp=0, kd=0, t_ff=tau_cmd
    """

    def __init__(self, p: ImpedanceParams) -> None:
        """Initialise with an ImpedanceParams instance (shared mutable)."""
        self._p = p

    # -- Core algorithm ---------------------------------------------------

    def update(self, current_pos: float, current_vel: float,
               target_pos: float, target_vel: float = 0.0) -> float:
        """Compute desired torque from position & velocity error.

        Formula:
            pos_err =  θ_target - θ
            vel_err =  θ_des    - θ_dot
            τ_cmd   =  K_imp * pos_err + B_imp * vel_err
            τ_cmd   =  clamp(τ_cmd, ± max_torque)

        Args:
            current_pos: motor actual position θ        [rad]
            current_vel: motor actual velocity θ_dot     [rad/s]
            target_pos:  desired position θ_target       [rad]
            target_vel:  desired velocity θ_des          [rad/s] (default 0)

        Returns:
            τ_cmd: desired torque [N·m], clamped to [-max_torque, +max_torque].
        """
        pos_err = target_pos - current_pos
        vel_err = target_vel - current_vel

        tau = self._p.k_imp * pos_err + self._p.b_imp * vel_err

        # Safety torque clamp
        tau = max(-self._p.max_torque,
                  min(self._p.max_torque, tau))
        return tau

    # -- Queries ----------------------------------------------------------

    @property
    def k_imp(self) -> float:
        """Virtual stiffness [N·m/rad]."""
        return self._p.k_imp

    @property
    def b_imp(self) -> float:
        """Virtual damping [N·m·s/rad]."""
        return self._p.b_imp

    @property
    def max_torque(self) -> float:
        """Safety torque limit [N·m]."""
        return self._p.max_torque

    # -- Setters ----------------------------------------------------------

    def set_k_imp(self, k: float) -> None:
        """Set virtual stiffness [N·m/rad].  Higher → stiffer, faster return."""
        self._p.k_imp = k

    def set_b_imp(self, b: float) -> None:
        """Set virtual damping [N·m·s/rad].  Higher → more viscous, less oscillation."""
        self._p.b_imp = b

    def set_max_torque(self, m: float) -> None:
        """Set safety torque clamp [N·m].  Limits max restoring torque."""
        self._p.max_torque = m
