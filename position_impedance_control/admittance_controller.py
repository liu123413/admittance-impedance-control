#!/usr/bin/env python3
"""
admittance_controller.py — First-Order Admittance Controller (Python 3)

Strictly equivalent to C++ ``admittance_controller.h``.

Formula:
  delta_dot = (tau_fb - K_imp * delta_theta) / B_imp
  delta_theta += delta_dot * dt
  delta_theta  = clamp(delta_theta, +/-max_delta)
  pos_cmd      = theta_target - delta_theta

MIT command (issued by caller):
  position=pos_cmd, velocity=0, kp=KP_FIXED, kd=KD_FIXED, torque_ff=0
"""

from dataclasses import dataclass


@dataclass
class AdmittanceParams:
    """Parameter struct — equivalent to C++ AdmittanceParams."""
    theta_target: float = 2.0       # [rad]  target position
    kp_fixed:     float = 10.0      # [N·m/rad]       inner-loop stiffness
    kd_fixed:     float = 0.10      # [N·m·s/rad]     inner-loop damping
    k_imp:        float = 2.0       # [N·m/rad]       virtual spring stiffness
    b_imp:        float = 0.12      # [N·m·s/rad]     virtual damping
    max_delta:    float = 2.0       # [rad]            max compliance travel
    bypass:       bool  = False     # True -> outer loop bypassed (pure PD)


class AdmittanceController:
    """
    First-order admittance controller.

    Maintains a virtual compliance displacement ``delta_theta`` that
    integrates external torque.  The larger the external torque, the
    further ``delta_theta`` grows, retreating the position command from
    the target -- making the motor compliant.
    """

    def __init__(self, p: AdmittanceParams) -> None:
        self._p = p
        self._delta_theta: float = 0.0
        self._pos_cmd:     float = 0.0
        self._bypass:      bool  = False

    # -- Core update -------------------------------------------------
    def update(self, tau_fb: float, dt: float) -> float:
        """Single-step first-order admittance.

        Args:
            tau_fb: filtered torque feedback [N.m]
            dt:     control period [s] (0.002 @ 500 Hz)

        Returns:
            Position command [rad] to write into MIT frame.
        """
        if self._bypass:
            self._delta_theta = 0.0
            self._pos_cmd = self._p.theta_target
            return self._pos_cmd

        # delta_theta_dot = (tau - K_imp * delta) / B_imp
        dd = (tau_fb - self._p.k_imp * self._delta_theta) / self._p.b_imp
        self._delta_theta += dd * dt
        self._delta_theta = max(-self._p.max_delta,
                                min(self._p.max_delta, self._delta_theta))

        self._pos_cmd = self._p.theta_target - self._delta_theta
        return self._pos_cmd

    # -- Queries -----------------------------------------------------
    @property
    def delta_theta(self) -> float:  return self._delta_theta
    @property
    def pos_cmd(self) -> float:      return self._pos_cmd
    @property
    def kp_fixed(self) -> float:     return self._p.kp_fixed
    @property
    def kd_fixed(self) -> float:     return self._p.kd_fixed
    @property
    def target(self) -> float:       return self._p.theta_target
    @property
    def bypass(self) -> bool:        return self._bypass

    # -- Setters -----------------------------------------------------
    def set_target(self, t: float) -> None:   self._p.theta_target = t
    def set_k_imp(self, k: float) -> None:    self._p.k_imp = k
    def set_b_imp(self, b: float) -> None:    self._p.b_imp = b
    def set_max_delta(self, m: float) -> None: self._p.max_delta = m
    def set_bypass(self, on: bool) -> None:   self._bypass = on

    def reset(self) -> None:
        self._delta_theta = 0.0
        self._pos_cmd = self._p.theta_target
