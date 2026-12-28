import numpy as np


def wrap_to_pi(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


class PosePIDController:
    r"""World-frame PID on pose with reference feedforward.

    .. math::

        \tau = R(\psi)^{\top} \left( M \nu_d + K_p e + K_d \dot{e}
               + K_i \textstyle\int e \right)

    x and y share their gains; yaw has its own.

    :param model: Vessel model exposing ``M_eff``.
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
        self.Kp = np.array([kp_pos, kp_pos, kp_yaw], dtype=float)
        self.Ki = np.array([ki_pos, ki_pos, ki_yaw], dtype=float)
        self.Kd = np.array([kd_pos, kd_pos, kd_yaw], dtype=float)
        self.max_integral = np.array(
            [max_integral_pos, max_integral_pos, max_integral_yaw], dtype=float)

    def reset(self):
        self.integral = np.zeros(3)
        self.error = np.zeros(3)
        self.error_rate = np.zeros(3)

    def compute_tau(self, eta, nu, eta_d, eta_d_dot, nu_d, dt):
        """Return the body-frame force ``[Fx, Fy, Mz]``.

        :param eta: Measured pose ``[x, y, psi]``.
        :param nu: Measured body velocity ``[u, v, r]``.
        :param eta_d: Reference pose.
        :param eta_d_dot: Reference velocity in the world frame.
        :param nu_d: Reference velocity in the body frame.
        :param dt: Time step in seconds.
        """
        self.error = np.asarray(eta_d, dtype=float) - eta
        self.error[2] = wrap_to_pi(self.error[2])
        # FIXME: subtracts a body-frame velocity from a world-frame reference,
        # which is only correct near zero heading.
        self.error_rate = np.asarray(eta_d_dot, dtype=float) - nu

        self.integral = np.clip(self.integral + self.error * dt,
                                -self.max_integral, self.max_integral)

        tau_world = (self.M @ nu_d + self.Kp * self.error
                     + self.Kd * self.error_rate + self.Ki * self.integral)
        c, s = np.cos(eta[2]), np.sin(eta[2])
        return np.array([c * tau_world[0] + s * tau_world[1],
                         -s * tau_world[0] + c * tau_world[1],
                         tau_world[2]])
