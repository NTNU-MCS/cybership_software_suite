import numpy as np


class FeedbackLinearizationController:
    """Model-based 3-DOF tracking law (feedback linearization incl. Coriolis).

        c = FeedbackLinearizationController(model=Shoebox(L,B,T), Kp=..., Kd=...)
        c.eta_signal, c.nu_signal = pose, vel                       # observer subscriber
        c.eta_d_signal, c.eta_d_dot_signal, c.eta_d_ddot_signal = ref  # guidance subscriber
        tau = c.compute_tau()                                       # control timer
    """

    def __init__(self, model, Kp, Kd):
        self.model = model                       # Shoebox: M_eff, D, C_RB, C_A, J
        self.Kp = np.asarray(Kp, dtype=float)
        self.Kd = np.asarray(Kd, dtype=float)
        # ---- incoming ROS signals (subscribers write here) ----
        self.eta_signal       = np.zeros(3)      # measured pose      [x, y, psi]
        self.nu_signal        = np.zeros(3)      # measured velocity  [u, v, r]
        self.eta_d_signal     = np.zeros(3)      # reference pose
        self.eta_d_dot_signal = np.zeros(3)      # reference velocity
        self.eta_d_ddot_signal= np.zeros(3)      # reference acceleration

    @staticmethod
    def Jdot(psi, r):
        c, s = np.cos(psi), np.sin(psi)
        return r * np.array([[-s, -c, 0.0], [c, -s, 0.0], [0.0, 0.0, 0.0]])

    @staticmethod
    def wrap(a):
        # Here you can rather use np.arctan2(np.sin(a), np.cos(a)) to wrap the angle to [-pi, pi]
        # return (a + np.pi) % (2.0 * np.pi) - np.pi
        return np.arctan2(np.sin(a), np.cos(a))

    def reset(self):
        """No integral state to clear."""

    def compute_tau(self, dt=None):
        """Return the body-frame force ``[Fx, Fy, Mz]``; ``dt`` is not used."""
        eta = np.asarray(self.eta_signal, float)
        nu  = np.asarray(self.nu_signal,  float)
        eta_d, eta_d_dot, eta_d_ddot = self.eta_d_signal, self.eta_d_dot_signal, self.eta_d_ddot_signal

        M = self.model.M_eff
        D = self.model.D
        J = self.model.J(eta)
        C = self.model.C_RB(nu) + self.model.C_A(nu)

        # We should rewrite this control law, but for now we will keep it as is.
        e = eta - eta_d
        e[2] = self.wrap(e[2])                         # wrap heading error
        e_dot = J @ nu - eta_d_dot                     # eta_dot - eta_d_dot
        a_cmd = eta_d_ddot - self.Kd @ e_dot - self.Kp @ e
        tau = C @ nu + D @ nu + M @ J.T @ (a_cmd - self.Jdot(eta[2], nu[2]) @ nu)
        return tau
