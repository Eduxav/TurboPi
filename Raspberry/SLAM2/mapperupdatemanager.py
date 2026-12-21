import math
import time
import threading
from app_config import calconfig

cfg = calconfig.load_config()


class MapperUpdateManager:
    """
    MapperUpdateManager conservador para evitar corrupção do mapa.

    Princípio:
      - movimento -> NÃO atualiza occupancy grid
      - pose/localização ruim -> NÃO atualiza occupancy grid
      - pose ainda estabilizando -> NÃO atualiza occupancy grid
      - pose estável e confiável -> permite mapper.update()

    O costmap pode continuar sendo reconstruído mesmo com o occupancy grid congelado.
    """

    def __init__(
        self,
        mapper,
        pose_est,
        state_provider,
        cliff_provider=None,
        mapper_lock=None,
    ):
        calconfig.subscribe(self)
        self.mapper = mapper
        self.pose_est = pose_est
        self.cfg = cfg
        self.state_provider = state_provider
        self.cliff_provider = cliff_provider or (lambda: False)
        self.mapper_lock = mapper_lock

        self._stop_evt = threading.Event()
        self._thread = None

        # controle explícito
        self._mapping_enabled = True
        self._freeze_map = False
        self._freeze_reason = ""
        self._force_mapping = False
        self._force_update_once = False

        # estado temporal
        self._last_update_t = 0.0
        self._last_snapshot_pose = None
        self._last_mapped_pose = None
        self._stationary_since = None
        self._good_pose_frames = 0
        self._last_motion_t = time.perf_counter()

        self._stats = {
            "update_count": 0,
            "skip_count": 0,
            "last_dt": 0.0,
            "last_q": 0.0,
            "last_reason": "",
            "mapping_enabled": True,
            "freeze_map": False,
            "freeze_reason": "",
            "force_mapping": False,
            "force_update_once": False,
            "good_pose_frames": 0,
        }

        self._costmap_lock = threading.RLock()
        self._last_costmap_t = 0.0
        self._costmap_dirty = True
        self._latest_costmap = None
        self._latest_costmap_stats = {
            "build_count": 0,
            "last_dt": 0.0,
            "last_t": 0.0,
            "last_reason": "",
            "valid": False,
        }

        self._last_skip_print_t = 0.0

    # -------------------------------------------------------------
    # Controle externo
    # -------------------------------------------------------------
    def set_mapping_enabled(self, enabled: bool):
        enabled = bool(enabled)

        # Reinicia os gates somente quando o estado realmente muda.
        # Chamadas repetidas com o mesmo valor não impedem o settle.
        if enabled != self._mapping_enabled:
            self._mapping_enabled = enabled
            self._reset_stability_gate()

        self._stats["mapping_enabled"] = self._mapping_enabled

    def set_freeze_map(self, freeze: bool, reason: str = ""):
        """
        Congela apenas a escrita no occupancy grid.

        O costmap e a thread continuam ativos. Os gates de estabilização são
        reiniciados somente em uma transição real de estado. Isso permite que
        set_freeze_map(False) seja chamado repetidamente sem impedir o mapper
        de completar o tempo de settle e os frames bons.
        """
        freeze = bool(freeze)
        changed = freeze != self._freeze_map

        self._freeze_map = freeze
        self._freeze_reason = str(reason or "manual") if freeze else ""
        self._stats["freeze_map"] = self._freeze_map
        self._stats["freeze_reason"] = self._freeze_reason

        if changed:
            self._reset_stability_gate()

    def is_mapping_frozen(self) -> bool:
        return (not self._mapping_enabled) or self._freeze_map

    def set_force_mapping(self, enabled: bool):
        """
        Ativa modo contínuo de diagnóstico.

        Mantém os bloqueios explícitos e de segurança:
          - mapping_enabled=False
          - freeze_map=True
          - hazard
          - scan ausente ou com poucos pontos

        Ignora temporariamente os gates automáticos de localização,
        movimento, settle, qualidade, estabilidade, mesma pose e cooldown.
        Não deve permanecer habilitado durante operação normal.
        """
        enabled = bool(enabled)
        if enabled != self._force_mapping:
            self._force_mapping = enabled
            self._reset_stability_gate()

        self._stats["force_mapping"] = self._force_mapping

    def force_update_once(self):
        """
        Solicita uma única escrita no occupancy grid.

        A solicitação permanece pendente enquanto houver freeze explícito,
        mapping desabilitado, hazard ou scan inválido. Ela só é consumida
        depois que mapper.update() termina com sucesso.
        """
        self._force_update_once = True
        self._stats["force_update_once"] = True

        # Sem worker, o chamador precisa de uma tentativa imediata.
        if not bool(getattr(self.cfg.Mapper_Update, "enable_thread", False)):
            return self.tick()

        return True

    def cancel_force_update_once(self):
        self._force_update_once = False
        self._stats["force_update_once"] = False

    def _reset_stability_gate(self):
        self._stationary_since = None
        self._good_pose_frames = 0
        self._last_snapshot_pose = None
        self._stats["good_pose_frames"] = 0

    # -------------------------------------------------------------
    # Thread
    # -------------------------------------------------------------
    def start(self):
        if not bool(getattr(self.cfg.Mapper_Update, "enable_thread", False)):
            return
        if self._thread and self._thread.is_alive():
            return

        self._stop_evt.clear()
        self._thread = threading.Thread(
            target=self._worker_loop,
            name="MapperUpdateManager",
            daemon=True,
        )
        self._thread.start()

    def stop(self, timeout=1.0):
        self._stop_evt.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=timeout)

    def _worker_loop(self):
        sleep_s = float(getattr(self.cfg.Mapper_Update, "worker_sleep_s", 0.05))

        while not self._stop_evt.is_set():
            try:
                updated = self.tick()
                if not updated:
                    self._maybe_build_costmap(reason="periodic")
            except Exception as e:
                print(f"[MapperUpdateManager] worker error: {e}")

            time.sleep(sleep_s)

    # -------------------------------------------------------------
    # Tick
    # -------------------------------------------------------------
    def tick(self):
        snap = self._build_snapshot()
        if snap is None:
            self._register_skip("snapshot_none")
            return False

        should, reason = self._should_update(snap)
        if not should:
            self._register_skip(reason)
            return False

        return self._run_update(snap, reason)

    # -------------------------------------------------------------
    # Snapshot
    # -------------------------------------------------------------
    def _build_snapshot(self):
        try:
            st = self.pose_est.get_state_info()
            q_st = float(st.get("lidar_quality", 0.0))
            lidar_ok = bool(st.get("lidar_ok", True))
            reject_reason = str(st.get("reject_reason", ""))
        except Exception:
            q_st = 0.0
            lidar_ok = False
            reject_reason = "state_info_error"

        try:
            snap = self.state_provider()
            if snap is None:
                return None
        except Exception as e:
            print(f"[MapperUpdateManager] snapshot error: {e}")
            return None

        lidarscan = snap.get("lidarscan")
        if lidarscan is not None:
            try:
                lidarscan = list(lidarscan)
            except Exception:
                pass

        return {
            "t": time.perf_counter(),
            "odo_x": float(snap.get("odo_x", 0.0)),
            "odo_y": float(snap.get("odo_y", 0.0)),
            "odo_th": float(snap.get("odo_th", 0.0)),
            "stationary": bool(snap.get("stationary", False)),
            "lidarscan": lidarscan,
            "lidarrange": float(snap.get("lidarrange", 0.0)),
            "lidarmin_m": float(snap.get("lidarmin_m", 0.0)),
            "hazard": bool(self.cliff_provider()),
            "lidar_quality": q_st,
            "lidar_ok": lidar_ok,
            "reject_reason": reject_reason,
        }

    # -------------------------------------------------------------
    # Helpers
    # -------------------------------------------------------------
    @staticmethod
    def _wrap_pi(a):
        return math.atan2(math.sin(a), math.cos(a))

    @classmethod
    def _pose_delta(cls, p0, p1):
        if p0 is None or p1 is None:
            return 0.0, 0.0

        dx = float(p1[0]) - float(p0[0])
        dy = float(p1[1]) - float(p0[1])
        dxy = math.hypot(dx, dy)
        dth = cls._wrap_pi(float(p1[2]) - float(p0[2]))
        return dxy, dth

    # -------------------------------------------------------------
    # Gate de escrita no mapa
    # -------------------------------------------------------------
    def _should_update(self, snap):
        now = float(snap["t"])
        q = float(snap["lidar_quality"])
        pose = (
            float(snap["odo_x"]),
            float(snap["odo_y"]),
            float(snap["odo_th"]),
        )

        # 0) bloqueios explícitos
        if not self._mapping_enabled:
            return False, "mapping_disabled"

        if self._freeze_map:
            return False, f"freeze:{self._freeze_reason or 'manual'}"

        # 1) segurança
        if snap["hazard"]:
            self._good_pose_frames = 0
            return False, "hazard"

        # 2) scan válido
        if snap["lidarscan"] is None:
            self._good_pose_frames = 0
            return False, "no_scan"

        try:
            n_scan = len(snap["lidarscan"])
        except Exception:
            n_scan = 0

        min_scan_points = int(getattr(self.cfg.Mapper_Update, "min_scan_points", 40))
        if n_scan < min_scan_points:
            self._good_pose_frames = 0
            return False, f"few_scan_points n={n_scan}"

        # Forçamento é deliberadamente posicionado após os bloqueios
        # explícitos/segurança/scan e antes dos gates automáticos.
        if self._force_mapping:
            return True, "force_mapping"

        if self._force_update_once:
            return True, "force_update_once"

        # 3) localizer rejeitou
        if not bool(snap["lidar_ok"]):
            self._good_pose_frames = 0
            reason = snap["reject_reason"] or "lidar_not_ok"
            return False, f"localizer_reject:{reason}"

        # 4) enquanto move, mapa fica congelado
        if not bool(snap["stationary"]):
            self._last_motion_t = now
            self._stationary_since = None
            self._good_pose_frames = 0
            self._last_snapshot_pose = pose
            return False, "moving"

        # 5) acabou de parar: inicia janela de estabilização
        if self._stationary_since is None:
            self._stationary_since = now
            self._good_pose_frames = 0
            self._last_snapshot_pose = pose
            return False, "stationary_enter"

        settle_time_s = float(
            getattr(self.cfg.Mapper_Update, "stationary_settle_time_s", 0.35)
        )
        stationary_age = now - self._stationary_since

        if stationary_age < settle_time_s:
            self._last_snapshot_pose = pose
            return False, f"settling t={stationary_age:.2f}"

        # 6) qualidade ruim NÃO acelera atualização; bloqueia mapa
        q_min_map = float(getattr(self.cfg.Mapper_Update, "q_min_map", 0.70))
        if q < q_min_map:
            self._good_pose_frames = 0
            self._last_snapshot_pose = pose
            return False, f"q_low q={q:.2f}<{q_min_map:.2f}"

        # 7) pose precisa estar estável enquanto parado
        max_pose_step_m = float(
            getattr(self.cfg.Mapper_Update, "max_stationary_pose_step_m", 0.020)
        )
        max_pose_step_deg = float(
            getattr(self.cfg.Mapper_Update, "max_stationary_pose_step_deg", 0.50)
        )

        dxy, dth = self._pose_delta(self._last_snapshot_pose, pose)
        dth_deg = abs(math.degrees(dth))
        self._last_snapshot_pose = pose

        if dxy > max_pose_step_m:
            self._good_pose_frames = 0
            return False, f"pose_xy_unstable d={dxy:.3f}"

        if dth_deg > max_pose_step_deg:
            self._good_pose_frames = 0
            return False, f"pose_yaw_unstable d={dth_deg:.2f}"

        # 8) exige vários frames bons consecutivos
        self._good_pose_frames += 1
        self._stats["good_pose_frames"] = self._good_pose_frames

        good_required = int(
            getattr(self.cfg.Mapper_Update, "good_pose_frames_required", 4)
        )

        if self._good_pose_frames < good_required:
            return False, f"confirming_pose {self._good_pose_frames}/{good_required}"

        # 9) evita regravar praticamente a mesma pose toda hora
        min_map_translation_m = float(
            getattr(self.cfg.Mapper_Update, "min_map_translation_m", 0.025)
        )
        min_map_yaw_deg = float(
            getattr(self.cfg.Mapper_Update, "min_map_yaw_deg", 1.0)
        )
        max_static_refresh_s = float(
            getattr(self.cfg.Mapper_Update, "max_static_refresh_s", 2.0)
        )

        if self._last_mapped_pose is not None:
            dm, dth_map = self._pose_delta(self._last_mapped_pose, pose)
            dth_map_deg = abs(math.degrees(dth_map))
            dt_refresh = now - self._last_update_t

            if (
                dm < min_map_translation_m
                and dth_map_deg < min_map_yaw_deg
                and dt_refresh < max_static_refresh_s
            ):
                return False, f"same_pose d={dm:.3f} yaw={dth_map_deg:.2f}"

        # 10) período mínimo entre escritas
        update_period_s = float(
            getattr(self.cfg.Mapper_Update, "update_period_good_s", 0.50)
        )
        dt_since = now - self._last_update_t

        if dt_since < update_period_s:
            return False, f"cooldown q={q:.2f} dt={dt_since:.2f}"

        return True, f"trusted q={q:.2f} stable={self._good_pose_frames}"

    # -------------------------------------------------------------
    # Escrita no mapper
    # -------------------------------------------------------------
    def _run_update(self, snap, reason):
        t1 = time.perf_counter()

        try:
            pose = (
                snap["odo_x"],
                snap["odo_y"],
                snap["odo_th"],
            )

            kwargs = dict(
                pose=pose,
                lidarscan=snap["lidarscan"],
                max_range=snap["lidarrange"],
                min_range=snap["lidarmin_m"],
                stationary=snap["stationary"],
            )

            if self.mapper_lock is not None:
                with self.mapper_lock:
                    self.mapper.update(**kwargs)
            else:
                self.mapper.update(**kwargs)

            # Consome o pedido somente depois de uma escrita bem-sucedida.
            if self._force_update_once:
                self._force_update_once = False
                self._stats["force_update_once"] = False

            dt = time.perf_counter() - t1
            self._last_update_t = float(snap["t"])
            self._last_mapped_pose = (
                float(pose[0]),
                float(pose[1]),
                float(pose[2]),
            )

            self._stats["update_count"] += 1
            self._stats["last_dt"] = dt
            self._stats["last_q"] = float(snap["lidar_quality"])
            self._stats["last_reason"] = reason

            self._costmap_dirty = True
            self._maybe_build_costmap(reason="after_mapper_update")

            if bool(getattr(self.cfg.Mapper_Update, "debug_logs", False)):
                print(
                    "[MapperUpdateManager] MAP UPDATE "
                    f"dt={dt*1000:.1f}ms "
                    f"reason={reason} "
                    f"pose=({pose[0]:+.3f},{pose[1]:+.3f},"
                    f"{math.degrees(pose[2]):+.2f}deg)"
                )

            return True

        except Exception as e:
            print(f"[MapperUpdateManager] update error: {e}")
            return False

    def _register_skip(self, reason):
        self._stats["skip_count"] += 1
        self._stats["last_reason"] = str(reason)

        if not bool(getattr(self.cfg.Mapper_Update, "debug_logs", False)):
            return

        now = time.perf_counter()
        period = float(
            getattr(self.cfg.Mapper_Update, "debug_skip_period_s", 1.0)
        )

        if (now - self._last_skip_print_t) >= period:
            self._last_skip_print_t = now
            print(f"[MapperUpdateManager] MAP HOLD reason={reason}")

    # -------------------------------------------------------------
    # Costmap
    # -------------------------------------------------------------
    def _maybe_build_costmap(self, reason="periodic"):
        if not bool(getattr(self.cfg.Mapper_Update, "enable_costmap_thread", True)):
            return False

        now = time.perf_counter()
        period_s = float(getattr(self.cfg.Mapper_Update, "costmap_period_s", 0.5))
        force_after_update = bool(
            getattr(self.cfg.Mapper_Update, "costmap_after_update", True)
        )

        if not force_after_update:
            if (now - self._last_costmap_t) < period_s:
                return False
        else:
            if (not self._costmap_dirty) and ((now - self._last_costmap_t) < period_s):
                return False

        robot_radius_m = float(getattr(self.cfg.car, "robot_radius_m", 0.13))
        resolution = float(getattr(self.cfg.SLAM2, "grid_res_m", 0.05))
        extra_margin_m = float(
            getattr(self.cfg.Mapper_Update, "costmap_extra_margin_m", 0.02)
        )
        gap_fill_cells = int(
            getattr(self.cfg.Mapper_Update, "costmap_gap_fill_cells", 0)
        )
        use_static_and_dynamic = bool(
            getattr(self.cfg.Mapper_Update, "costmap_use_dynamic", False)
        )

        t1 = time.perf_counter()

        try:
            kwargs = dict(
                resolution=resolution,
                robot_radius_m=robot_radius_m,
                extra_margin_m=extra_margin_m,
                return_mode="binary",
                use_static_and_dynamic=use_static_and_dynamic,
                gap_fill_cells=gap_fill_cells,
                use_edt_clearance=False,
                use_clearance_cost=False,
            )

            if self.mapper_lock is not None:
                with self.mapper_lock:
                    costmap_bin, blocked, dist = (
                        self.mapper.build_costmap_for_planning_from_prob(**kwargs)
                    )
            else:
                costmap_bin, blocked, dist = (
                    self.mapper.build_costmap_for_planning_from_prob(**kwargs)
                )

            dt = time.perf_counter() - t1

            with self._costmap_lock:
                self._latest_costmap = {
                    "costmap_bin": costmap_bin,
                    "blocked": blocked,
                    "dist": dist,
                    "t": now,
                    "resolution": resolution,
                    "robot_radius_m": robot_radius_m,
                }

                self._last_costmap_t = now
                self._costmap_dirty = False

                self._latest_costmap_stats["build_count"] += 1
                self._latest_costmap_stats["last_dt"] = dt
                self._latest_costmap_stats["last_t"] = now
                self._latest_costmap_stats["last_reason"] = reason
                self._latest_costmap_stats["valid"] = True

            if (
                dt > 0.05
                and bool(getattr(self.cfg.Mapper_Update, "debug_logs", False))
            ):
                print(
                    f"[MapperUpdateManager] costmap dt={dt:.3f}s reason={reason}"
                )

            return True

        except Exception as e:
            print(f"[MapperUpdateManager] costmap error: {e}")
            return False

    def get_latest_costmap(self, max_age_s=2.0):
        now = time.perf_counter()

        with self._costmap_lock:
            cm = self._latest_costmap
            if cm is None:
                return None

            age = now - float(cm.get("t", 0.0))
            if age > float(max_age_s):
                return None

            return cm

    def get_stats(self):
        d = dict(self._stats)
        d["mapping_enabled"] = self._mapping_enabled
        d["freeze_map"] = self._freeze_map
        d["freeze_reason"] = self._freeze_reason
        d["force_mapping"] = self._force_mapping
        d["force_update_once"] = self._force_update_once
        d["good_pose_frames"] = self._good_pose_frames

        with self._costmap_lock:
            d["costmap"] = dict(self._latest_costmap_stats)

        return d

    def on_calibration_update(self, cfg_new):
        self.cfg = cfg_new
