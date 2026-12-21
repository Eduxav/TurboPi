# app_config.py
import os, yaml, time
from types import SimpleNamespace
import ast

class CalibManager:
    def __init__(self):
        self.subscribers = []
        self.data = None
        self._last_good_dict = None  # guarda última config boa (dict)

    # -------------------------
    # conversões NS <-> dict
    # -------------------------
    def _from_ns(self, obj):
        if isinstance(obj, SimpleNamespace):
            return {k: self._from_ns(v) for k, v in vars(obj).items()}
        if isinstance(obj, (list, tuple)):
            return [self._from_ns(x) for x in obj]
        return obj

    def _to_ns(self, d):
        if isinstance(d, dict):
            return SimpleNamespace(**{k: self._to_ns(v) for k, v in d.items()})
        if isinstance(d, list):
            return [self._to_ns(x) for x in d]
        return d

    # -------------------------
    # helpers: acesso seguro
    # -------------------------
    def _get(self, d, path, default=None):
        cur = d
        for key in path:
            if not isinstance(cur, dict) or key not in cur:
                return default
            cur = cur[key]
        return cur

    def _set(self, d, path, value):
        cur = d
        for key in path[:-1]:
            if key not in cur or not isinstance(cur[key], dict):
                cur[key] = {}
            cur = cur[key]
        cur[path[-1]] = value

    # -------------------------
    # sanitização: SOC points
    # -------------------------
    def _normalize_points_2s(self, pts):
        """
        Retorna lista de [float, int] ordenada.
        Aceita:
          - [[6.0,0], [6.5,10], ...]
          - [(6.0,0), ...]
          - ["[6.0, 0]", "[6.5, 10]", ...]
          - formato quebrado: ['[6.0', '0]', '[6.5', '10]', ...]
        """
        if pts is None:
            return None

        out = []

        # formato quebrado (tokens)
        if isinstance(pts, list) and pts and all(isinstance(x, str) for x in pts):
            # tenta recompor pares até fechar ']'
            buf = ""
            for s in pts:
                buf += (s.strip() + " ")
                if "]" in s:
                    try:
                        pair = ast.literal_eval(buf.strip())
                        if isinstance(pair, (list, tuple)) and len(pair) == 2:
                            out.append([float(pair[0]), int(pair[1])])
                        buf = ""
                    except Exception:
                        buf = ""
            if out:
                out.sort(key=lambda x: x[0])
                return out

        # formato normal: lista de pares
        if isinstance(pts, (list, tuple)):
            for item in pts:
                if isinstance(item, (list, tuple)) and len(item) == 2:
                    out.append([float(item[0]), int(item[1])])
                elif isinstance(item, str):
                    # string do tipo "[6.0, 0]"
                    try:
                        pair = ast.literal_eval(item.strip())
                        if isinstance(pair, (list, tuple)) and len(pair) == 2:
                            out.append([float(pair[0]), int(pair[1])])
                    except Exception:
                        pass

        if not out:
            raise ValueError(f"battery.soc_ocv.points_2s inválido: {pts!r}")

        out.sort(key=lambda x: x[0])
        return out

    def _sanitize_dict(self, data: dict) -> dict:
        """
        Ajusta campos conhecidos para tipos corretos.
        Se algo estiver inválido, lança exceção (para o reload fazer fallback).
        """
        if not isinstance(data, dict):
            raise ValueError("Config YAML raiz não é dict.")

        # normaliza points_2s se existir
        pts = self._get(data, ["battery", "soc_ocv", "points_2s"], default=None)
        if pts is not None:
            pts_norm = self._normalize_points_2s(pts)
            self._set(data, ["battery", "soc_ocv", "points_2s"], pts_norm)

        return data

    # -------------------------
    # API
    # -------------------------
    def subscribe(self, obj):
        self.subscribers.append(obj)

    def load_config(self, path: str = None):
        path = path or os.environ.get("APP_CONFIG", "Calibration.yaml")
        if not os.path.exists(path):
            raise FileNotFoundError(f"Arquivo de configuração não encontrado: {path}")

        with open(path, "r", encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}

        raw = self._sanitize_dict(raw)  # <-- aqui evita crash futuro
        self._last_good_dict = raw
        self.data = self._to_ns(raw)
        return self.data

    def reload(self, path: str = None, auto_fix_writeback: bool = False):
        """
        Recarrega o YAML sem derrubar o sistema.
        Se YAML inválido: mantém config anterior e só loga.
        """
        path = path or os.environ.get("APP_CONFIG", "Calibration.yaml")

        try:
            with open(path, "r", encoding="utf-8") as f:
                raw = yaml.safe_load(f) or {}

            raw = self._sanitize_dict(raw)

            # opcional: regravar YAML corrigido (DESLIGADO por padrão)
            if auto_fix_writeback:
                try:
                    with open(path, "w", encoding="utf-8") as f:
                        yaml.safe_dump(raw, f, sort_keys=False, allow_unicode=True)
                except Exception as e:
                    print(f"[CalibManager] Aviso: não consegui regravar YAML corrigido: {e}")

            self._last_good_dict = raw
            self.data = self._to_ns(raw)

        except Exception as e:
            # fallback sem crash
            print(f"[CalibManager] ERRO ao recarregar '{path}': {e}")
            if self._last_good_dict is not None:
                print("[CalibManager] Mantendo última calibração válida em memória.")
                self.data = self._to_ns(self._last_good_dict)
            else:
                print("[CalibManager] Sem calibração válida anterior; mantendo self.data atual.")

        # notifica inscritos (com o que estiver válido)
        if self.data is not None:
            for obj in self.subscribers:
                try:
                    obj.on_calibration_update(self.data)
                except Exception as e:
                    print(f"[CalibManager] ERRO notificando {obj}: {e}")

# singleton
calconfig = CalibManager()
