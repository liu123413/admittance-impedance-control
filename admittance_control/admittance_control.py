#!/usr/bin/env python3
"""
admittance_control.py — Admittance Controller (Second-Order)

Physical difference from admittance control (first-order):
  First-order: delta_dot = (tau - K*delta) / B           -> spring + damper (no mass)
  Second-order: delta_ddot = (tau - B*d_dot - K*delta) / J -> mass-spring-damper

With inertia J_imp, the system has "memory" of velocity.  When you push
the motor, it accelerates like a heavy object.  When you release it, it
glides on virtual ice before the spring gently pulls it back — just
like a real mechanical system.

Continuous-time:
    J_imp * delta_ddot + B_imp * delta_dot + K_imp * delta = tau_filtered

Discrete (Euler @ 500 Hz, dt = 0.002 s):
    1. dd_theta = (tau - B*d_theta_{k-1} - K*delta_{k-1}) / J_imp
    2. d_theta  += dd_theta * dt
    3. delta    += d_theta * dt
    4. delta    = clamp(delta, +/-max_delta)    -> if clamped: d_theta = 0
    5. pos_cmd  = target - delta
"""

from dataclasses import dataclass


@dataclass
class AdmittanceParams:
    """Second-order admittance parameters."""
    theta_target: float = 2.0       # [rad]  target position
    kp_fixed:     float = 15.0      # [N.m/rad]       inner-loop stiffness
    kd_fixed:     float = 0.20      # [N.m.s/rad]     inner-loop damping
    k_imp:        float = 2.0       # [N.m/rad]       virtual spring
    b_imp:        float = 0.40      # [N.m.s/rad]     virtual damper
    j_imp:        float = 0.08      # [N.m.s^2/rad]   virtual inertia (MASS)
    max_delta:    float = 2.0       # [rad]            max compliance travel
    bypass:       bool  = False     # True -> outer loop bypassed (pure PD)


class AdmittanceController:
    """
    Second-order admittance controller with virtual inertia.

    Maintains two state variables:
      _delta_theta — virtual compliant displacement [rad]
      _d_theta     — virtual compliant velocity [rad/s]

    The inertia J_imp gives the system "weight": a push accelerates it,
    releasing lets it glide with stored momentum.
    """

    def __init__(self, p: AdmittanceParams) -> None:
        self._p = p
        self._delta_theta: float = 0.0
        self._d_theta:     float = 0.0
        self._pos_cmd:     float = 0.0
        self._bypass:      bool  = False

    # -- Core update -------------------------------------------------
    def update(self, tau_fb: float, dt: float) -> float:
        """Single-step second-order admittance.

        Args:
            tau_fb: filtered torque feedback [N.m]
            dt:     control period [s] (0.002 @ 500 Hz)

        Returns:
            Position command [rad] to write into MIT frame.
        """
        if self._bypass:
            self._delta_theta = 0.0
            self._d_theta     = 0.0
            self._pos_cmd     = self._p.theta_target
            return self._pos_cmd

        # 1. Virtual acceleration: J * delta_ddot = tau - B*d_dot - K*delta
        j_safe = max(1e-4, self._p.j_imp)  # protect divide-by-zero
        dd_theta = (tau_fb
                    - self._p.b_imp * self._d_theta
                    - self._p.k_imp * self._delta_theta) / j_safe

        # 2. Euler: acceleration -> velocity
        self._d_theta += dd_theta * dt

        # 3. Euler: velocity -> displacement
        self._delta_theta += self._d_theta * dt

        # 4. Safety clamp + boundary velocity reset (anti-windup)
        if self._delta_theta > self._p.max_delta:
            self._delta_theta = self._p.max_delta
            self._d_theta     = 0.0
        elif self._delta_theta < -self._p.max_delta:
            self._delta_theta = -self._p.max_delta
            self._d_theta     = 0.0

        # 5. Position command retreat
        self._pos_cmd = self._p.theta_target - self._delta_theta
        return self._pos_cmd

    # -- Queries -----------------------------------------------------
    @property
    def delta_theta(self) -> float:  return self._delta_theta
    @property
    def d_theta(self) -> float:      return self._d_theta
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
    def set_j_imp(self, j: float) -> None:    self._p.j_imp = j
    def set_max_delta(self, m: float) -> None: self._p.max_delta = m
    def set_bypass(self, on: bool) -> None:   self._bypass = on

    def reset(self) -> None:
        self._delta_theta = 0.0
        self._d_theta     = 0.0
        self._pos_cmd     = self._p.theta_target
