import time, csv, os, math
from collections import deque

class PursuitLogger:
    def __init__(self, csv_path="/home/pi/pursuit_log.csv", ring_size=2000, flush_every=25):
        self.csv_path = csv_path
        self.ring = deque(maxlen=ring_size)
        self.flush_every = int(flush_every)
        self._n = 0
        self._t0 = time.time()
        self._last_event = ""

        os.makedirs(os.path.dirname(csv_path), exist_ok=True)
        self._init_csv()

    def _init_csv(self):
        new_file = not os.path.exists(self.csv_path) or os.path.getsize(self.csv_path) == 0
        self._f = open(self.csv_path, "a", newline="")
        self._w = csv.writer(self._f)
        if new_file:
            self._w.writerow([
                # time
                "t_wall","t_rel","dt",
                # pose & target
                "x","y","th","tx","ty","target_ang","alpha","dist",
                # heading + direction
                "hx","hy","dx","dy","dot","direction",
                # hysteresis / state
                "turn_only","enter_turn","exit_turn","dead_w",
                # angular control
                "turn_wkp","w_raw","ang_ratio","w_clamped","w_sat",
                # linear control
                "vkp","dist_cm","k_turn","speed_cmps_raw","speed_cmps","min_v","max_v",
                "speed_cmd_raw","speed_cmd","v_sat","v_forced_min",
                # extras
                "note"
            ])

    def log(self, row: dict, note: str = ""):
        t_wall = time.time()
        row_out = [
            t_wall,
            t_wall - self._t0,
            row.get("dt", 0.0),

            row.get("x"), row.get("y"), row.get("th"),
            row.get("tx"), row.get("ty"),
            row.get("target_ang"), row.get("alpha"),
            row.get("dist"),

            row.get("hx"), row.get("hy"),
            row.get("dx"), row.get("dy"),
            row.get("dot"), row.get("direction"),

            int(bool(row.get("turn_only"))),
            row.get("enter_turn"), row.get("exit_turn"), row.get("dead_w"),

            row.get("turn_wkp"),
            row.get("w_raw"), row.get("ang_ratio"),
            row.get("w_clamped"), int(bool(row.get("w_sat"))),

            row.get("vkp"),
            row.get("dist_cm"),
            row.get("k_turn"),
            row.get("speed_cmps_raw"),
            row.get("speed_cmps"),
            row.get("min_v"), row.get("max_v"),
            row.get("speed_cmd_raw"),
            row.get("speed_cmd"),
            int(bool(row.get("v_sat"))),
            int(bool(row.get("v_forced_min"))),

            note or ""
        ]

        self.ring.append(row_out)
        self._w.writerow(row_out)
        self._n += 1
        if (self._n % self.flush_every) == 0:
            self._f.flush()

    def event(self, msg: str):
        # evita spammar eventos repetidos
        if msg != self._last_event:
            self._last_event = msg
            print("[PURSUI_EVT]", msg)

    def close(self):
        try:
            self._f.flush()
            self._f.close()
        except Exception:
            pass
