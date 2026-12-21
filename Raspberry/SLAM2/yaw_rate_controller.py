import time
import math

def wrap_pi(a: float) -> float:
    return float(math.atan2(math.sin(a), math.cos(a)))

def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


class YawRateController:
    """
    Fecha a malha do yaw rate (w) usando theta do odom/IMU:
      w_meas = d(theta)/dt  (com filtro)
    Saída: w_cmd (rad/s) para enviar ao move_forward(... angular_rate_rps=w_cmd)
    """

    def __init__(self, cfg):
        self.cfg = cfg
        self._t_prev = None
        self._th_prev = None

        self._w_meas_f = 0.0
        self._iw = 0.0
        self._w_cmd_prev = 0.0

    def update_measurement(self, th_rad: float, now: float) -> tuple[float, float]:
        """
        Retorna (w_meas_f, dt)
        """
        if self._t_prev is None:
            self._t_prev = now
            self._th_prev = th_rad
            return 0.0, 1e-3

        # dentro do update_measurement()
        dt = max(1e-3, now - self._t_prev)     # NÃO cap em 0.08 aqui
        dth = wrap_pi(th_rad - self._th_prev)

        # clamp de giro impossível (protege glitch do theta)
        w_meas = dth / dt
        w_meas = clamp(w_meas, -3.5, +3.5)     # ajuste conforme seu robô

        # filtro EMA mais lento
        tau = float(getattr(self.cfg.SLAM2, "w_meas_tau_s", 0.25))  # aumente
        a = dt / (tau + dt)
        self._w_meas_f += a * (w_meas - self._w_meas_f)

        self._t_prev = now
        self._th_prev = th_rad
        
        
        return float(self._w_meas_f), float(dt)

    def compute(self, w_ref: float, w_meas: float, dt: float) -> float:
        w_max = float(self.cfg.car.max_radratio_rps)

        kp = float(getattr(self.cfg.SLAM2, "w_cl_kp", 0.9))
        ki = float(getattr(self.cfg.SLAM2, "w_cl_ki", 0.7))
        i_max = float(getattr(self.cfg.SLAM2, "w_cl_i_max", 1.2))

        # deadzone do erro (não do comando)
        ew_dead = float(getattr(self.cfg.SLAM2, "w_err_dead", 0.03))  # rad/s
        e = float(w_ref - w_meas)
        if abs(e) < ew_dead:
            e = 0.0

        # PI (forma incremental simples)
        w_unsat = kp * e + self._iw
        w_sat = clamp(w_unsat, -w_max, +w_max)

        if w_sat != w_unsat:
            # saturou: corta integral pra não empilhar
            self._iw *= 0.6   # ou zera: self._iw = 0.0
        else:
            self._iw += ki * e * dt
            self._iw = clamp(self._iw, -i_max, +i_max)

       
        # slew no comando final
        slew = float(getattr(self.cfg.SLAM2, "w_cmd_slew_rps2", 6.0))  # rad/s²
        dw = slew * dt
        w_out = clamp(w_sat, self._w_cmd_prev - dw, self._w_cmd_prev + dw)
        self._w_cmd_prev = w_out

        # deadzone final do comando (pra parar tremedeira)
        w_dead = float(getattr(self.cfg.SLAM2, "w_cmd_dead", 0.05))  # rad/s
        if abs(w_out) < w_dead:
            w_out = 0.0
            self._w_cmd_prev = 0.0

        return float(w_out)

    def reset(self):
        self._iw = 0.0
        self._w_cmd_prev = 0.0
        self._w_meas_f = 0.0
        self._t_prev = None
        self._th_prev = None
