import numpy as np

from cybership_controller.utils import wrap_to_pi

from .reference_filter import Rz


class PosePIDController:
    r"""World-frame PID on pose with reference feedforward.

    .. math::

        \tau = R(\psi)^{\top} \left( K_p e + K_i \textstyle\int e + K_d \dot{e} \right)
               + M \dot{\nu}_d + D \nu_d

    with the errors in the world frame,

    .. math::

        e = \eta_d - \eta, \qquad \dot{e} = \dot{\eta}_d - R(\psi) \nu,

    and the reference velocity and acceleration in the body frame,

    .. math::

        \nu_d = R(\psi)^{\top} \dot{\eta}_d, \qquad
        \dot{\nu}_d = R(\psi)^{\top} \ddot{\eta}_d + \dot{R}(\psi)^{\top} \dot{\eta}_d .

    The feedforward is the force that moves the model along the reference, without
    the small Coriolis force. The integral is in the world frame, because a current
    or wind has a constant direction there. x and y share their gains; yaw has its
    own.

    :param model: Vessel model exposing ``M_eff`` and ``D``.
    """

    def __init__(self, model, kp_pos, ki_pos, kd_pos, kp_yaw, ki_yaw, kd_yaw,
                 max_integral_pos, max_integral_yaw):
        self.configure(model, kp_pos, ki_pos, kd_pos, kp_yaw, ki_yaw, kd_yaw,
                       max_integral_pos, max_integral_yaw)
        self.reset()

    def configure(self, model, kp_pos, ki_pos, kd_pos, kp_yaw, ki_yaw, kd_yaw,
                  max_integral_pos, max_integral_yaw):
        """Change the vessel model, gains and limits; keeps the integral."""
        self.M = model.M_eff
        self.D = model.D
        self.Kp = np.array([kp_pos, kp_pos, kp_yaw], dtype=float)
        self.Ki = np.array([ki_pos, ki_pos, ki_yaw], dtype=float)
        self.Kd = np.array([kd_pos, kd_pos, kd_yaw], dtype=float)
        self.max_integral = np.array(
            [max_integral_pos, max_integral_pos, max_integral_yaw], dtype=float)

    def reset(self):
        self.integral = np.zeros(3)
        self.error = np.zeros(3)
        self.error_rate = np.zeros(3)

    def compute_tau(self, eta, nu, eta_d, eta_d_dot, eta_d_ddot, dt):
        """Return the body-frame force ``[Fx, Fy, Mz]``.

        :param eta: Measured pose ``[x, y, psi]``.
        :param nu: Measured body velocity ``[u, v, r]``.
        :param eta_d: Reference pose.
        :param eta_d_dot: Reference velocity in the world frame.
        :param eta_d_ddot: Reference acceleration in the world frame.
        :param dt: Time step in seconds.
        """
        eta_d_dot = np.asarray(eta_d_dot, dtype=float)
        to_world = Rz(eta[2])
        to_body = to_world.T

        self.error = np.asarray(eta_d, dtype=float) - eta
        self.error[2] = wrap_to_pi(self.error[2])
        self.error_rate = eta_d_dot - to_world @ nu

        self.integral = np.clip(self.integral + self.error * dt,
                                -self.max_integral, self.max_integral)

        feedback = to_body @ (self.Kp * self.error + self.Ki * self.integral
                              + self.Kd * self.error_rate)

        nu_d = to_body @ eta_d_dot
        # The second term is the derivative of to_body: the reference turns when
        # it is seen from a turning vessel
        nu_d_dot = to_body @ eta_d_ddot + nu[2] * np.array([nu_d[1], -nu_d[0], 0.0])
        return feedback + self.M @ nu_d_dot + self.D @ nu_d
