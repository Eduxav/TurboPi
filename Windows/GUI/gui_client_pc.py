#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
GUI Cliente PC - TurboPi
Compatível com robot_server.py (ZMQ PUB 5556 / PULL 5557)

- Recebe telemetria pelo SUB tcp://PI:5556
- Envia comandos pelo PUSH tcp://PI:5557
- Menu completo:
   * Configuração: abre/edita Calibration.yaml remoto via SFTP
   * Adicionar Usuário: captura frame atual (vindo do Pi) e salva no PC
   * Help

Obs:
- O Pi NÃO recarrega cfg sozinho (cfg foi carregado no boot).
  Depois de salvar YAML, enviamos cmd "reload_config".
  Se quiser reload em runtime, adicione um handler simples no Pi.
"""

import os, re, time, math, zlib, threading
import numpy as np
import cv2
import zmq, msgpack
import yaml
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from PIL import Image, ImageTk
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
from Communication.Find_Rasp import RaspberryDiscovery
# SFTP/SSH
try:
    import paramiko
except Exception:
    paramiko = None
from typing import Dict, Any

import subprocess, sys
from pathlib import Path

# ==========================
# CONFIG (ajuste aqui)
# ==========================
PI_PUB_PORT = 5556
PI_PULL_PORT= 5557

PI_SSH_USER = "pi"
PI_SSH_PASS = os.environ.get("RASPBOT_SSH_PASSWORD")
PI_CFG_PATH = "/home/pi/RaspBot_V1.1/Calibration.yaml"

 # largura base que você usava nos widgets (260)
RIGHT_PANEL_BASE_W = 260
RIGHT_PANEL_WIDTH  = int(RIGHT_PANEL_BASE_W * 1.5)  # +50% = 390
RIGHT_PANEL_HEIGHT   = 420  # ajusta se precisar mais/menos altura




class VoiceAgentManager:
    """
    Controla o pc_voice_agent.py rodando em background no PC.
    """
    def __init__(self, script_path: Path):
        self.script_path = script_path
        self.proc = None

    def start(self, pi_ip: str | None = None):
        # já está rodando?
        if self.proc is not None and self.proc.poll() is None:
            return
        try:
            env = os.environ.copy()

            # passa o IP do Raspberry (novo)
            if pi_ip:
                env["RASPBOT_PI_IP"] = str(pi_ip).strip()

            self.proc = subprocess.Popen(
                [sys.executable, "-u", "-m", "AI.pc_voice_agent_v2"],
                cwd=str(self.script_path.parent.parent),
                text=True,
                bufsize=1,
                env=env,
            )

            print(f"✅ pc_voice_agent iniciado: {self.script_path} (pi_ip={pi_ip})")
        except Exception as e:
            print(f"❌ Erro ao iniciar pc_voice_agent: {e}")

    def stop(self):
        if self.proc is None:
            return
        try:
            if self.proc.poll() is None:
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=3)
                except Exception:
                    pass
        finally:
            self.proc = None
            print("🛑 pc_voice_agent parado")

# ==========================
# Joystick simples em Tk
# ==========================
class Joystick(tk.Canvas):
    """
    Joystick 2D simples.
    callback(x_norm, y_norm) com valores em [-1..1]
    """
    def __init__(self, parent, size=260, radius=110, knob_size=18, callback=None):
        super().__init__(parent, width=size, height=size, bg="#111", highlightthickness=0)
        self.size = size
        self.radius = radius
        self.knob_size = knob_size
        self.callback = callback

        self.cx = size/2
        self.cy = size/2
        self.knob = None
        self.dragging = False

        # base
        self.create_oval(self.cx-radius, self.cy-radius,
                         self.cx+radius, self.cy+radius,
                         outline="#444", width=2)
        self.create_line(self.cx-radius, self.cy, self.cx+radius, self.cy, fill="#222")
        self.create_line(self.cx, self.cy-radius, self.cx, self.cy+radius, fill="#222")

        # knob
        self.knob = self.create_oval(self.cx-knob_size, self.cy-knob_size,
                                     self.cx+knob_size, self.cy+knob_size,
                                     fill="#5ad", outline="")

        self.bind("<Button-1>", self._on_down)
        self.bind("<B1-Motion>", self._on_move)
        self.bind("<ButtonRelease-1>", self._on_up)

    def _clamp(self, x, y):
        dx = x - self.cx
        dy = y - self.cy
        d = math.hypot(dx, dy)
        if d > self.radius:
            s = self.radius / d
            dx *= s; dy *= s
        return self.cx+dx, self.cy+dy

    def _emit(self, x, y):
        dx = (x - self.cx) / self.radius
        dy = (y - self.cy) / self.radius
        dx = max(-1, min(1, dx))
        dy = max(-1, min(1, dy))
        if self.callback:
            self.callback(dx, dy)

    def _on_down(self, e):
        self.dragging = True
        x, y = self._clamp(e.x, e.y)
        self.coords(self.knob, x-self.knob_size, y-self.knob_size,
                               x+self.knob_size, y+self.knob_size)
        self._emit(x, y)

    def _on_move(self, e):
        if not self.dragging: return
        x, y = self._clamp(e.x, e.y)
        self.coords(self.knob, x-self.knob_size, y-self.knob_size,
                               x+self.knob_size, y+self.knob_size)
        self._emit(x, y)

    def _on_up(self, e):
        self.dragging = False
        # volta pro centro
        x, y = self.cx, self.cy
        self.coords(self.knob, x-self.knob_size, y-self.knob_size,
                               x+self.knob_size, y+self.knob_size)
        self._emit(x, y)


# ==========================
# Link ZMQ com Raspberry
# ==========================
class RobotLink:
    def __init__(self, ip):
        self.ip = ip
        self.ctx = zmq.Context.instance()

        self.sub = self.ctx.socket(zmq.SUB)
        self.sub.connect(f"tcp://{ip}:{PI_PUB_PORT}")
        self.sub.setsockopt(zmq.SUBSCRIBE, b"")
        self.sub.RCVTIMEO = 50

        self.push = self.ctx.socket(zmq.PUSH)
        self.push.connect(f"tcp://{ip}:{PI_PULL_PORT}")

        self.last_telem = None
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.th = threading.Thread(target=self._rx_loop, daemon=True)

    def start(self):
        self.th.start()

    def close(self):
        self.stop.set()

    def _rx_loop(self):
        while not self.stop.is_set():
            try:
                raw = self.sub.recv()
                telem = msgpack.unpackb(raw, raw=False)
                with self.lock:
                    self.last_telem = telem
            except zmq.Again:
                pass
            except Exception:
                pass

    def get_telem(self):
        with self.lock:
            return self.last_telem

    # -------------------------
    # envio baixo nível (PUSH)
    # -------------------------
    def _send(self, msg: dict):
        if not isinstance(msg, dict) or "type" not in msg:
            print("[RobotLink] msg inválida:", msg)
            return
        payload = msg.get("payload") or {}
        if not isinstance(payload, dict):
            payload = {"value": payload}
        msg = {"type": str(msg["type"]), "payload": payload}

        try:
            self.push.send(msgpack.packb(msg, use_bin_type=True))
        except Exception as e:
            print("[send ERR]", e)

    # -------------------------
    # ✅ voice_agent (padrão único)
    # -------------------------
    def send_voice_agent(
        self,
        *,
        commands_v2=None,
        response_text="",
        transcribed_text="",
        llm_was_called=False,
        response_time_ms=0,
        doa_centered_deg=None,
        max_energy=None,
        commands=None,
    ):
        # normalizações
        if isinstance(commands_v2, dict):
            commands_v2 = [commands_v2]
        if not isinstance(commands_v2, list):
            commands_v2 = []

 
        if not isinstance(commands, list):
            commands = []

        payload = {
            "commands_v2": commands_v2,
            "commands": commands,
            "response_text": response_text or "",
            "transcribed_text": transcribed_text or "",
            "llm_was_called": bool(llm_was_called),
            "response_time_ms": float(response_time_ms or 0),
            "doa_centered_deg": doa_centered_deg,
            "max_energy": max_energy,
            "ts": time.time(),
        }
        self._send({"type": "voice_agent", "payload": payload})

    # -------------------------
    # ✅ send_cmd agora vira wrapper de commands_v2
    # -------------------------
    def send_cmd(self, cmd_type, payload=None):
        """
        Antes: mandava {"type":cmd_type,"payload":payload} direto pro apply_command.
        Agora: empacota em voice_agent.commands_v2 e cai no handle_voice_agent.
        """
        if payload is None:
            payload = {}

        # permite passar msg pronta também
        if isinstance(cmd_type, dict):
            ctype = cmd_type.get("type")
            cpay  = cmd_type.get("payload", {})
        else:
            ctype = str(cmd_type)
            cpay  = payload

        if cpay is None:
            cpay = {}
        if not isinstance(cpay, dict):
            cpay = {"value": cpay}

        self.send_voice_agent(
            commands_v2=[{"type": ctype, "payload": cpay}],
            # meta opcional (pode deixar vazio)
            response_text="",
            transcribed_text="",
            llm_was_called=False,
            response_time_ms=0
        )

class BatteryWidget(tk.Canvas):
    """
    Widget de bateria (5 barras) + raio central quando status == 'charging'.

    - set_batcharge(bat_per): atualiza barras e texto
    - set_status(cand): controla APENAS o raio
        cand == "charging"    -> mostra raio
        cand == "discharging" -> esconde raio
        else                  -> mantém estado anterior (não muda)
    """

    def __init__(self, master, width=160, height=70, ui_scale=1.0, **kw):
        self.ui_scale = float(ui_scale)
        w = int(width * self.ui_scale)
        h = int(height * self.ui_scale)

        super().__init__(master, width=w, height=h,
                         highlightthickness=0,
                         bg=master.cget("bg"), **kw)

        self.w = w
        self.h = h

        self.batper = None
        self.status = "unknown"          # status atual (texto)
        self._bolt_visible = False       # estado atual do raio (para "manter anterior")

        # itens do canvas
        self._outline_id = None
        self._tip_id = None
        self._bar_ids = []
        self._text_id = None
        self._bolt_id = None

        # coords do corpo
        self._x0 = self._y0 = self._x1 = self._y1 = 0

        self._draw_static()

    # -------------------------
    # desenho base
    # -------------------------
    def _draw_static(self):
        self.delete("all")

        pad = int(6 * self.ui_scale)
        tip_w = int(10 * self.ui_scale)
        tip_h = int(20 * self.ui_scale)

        # corpo
        x0, y0 = pad, pad
        x1, y1 = self.w - pad - tip_w, self.h - pad
        self._x0, self._y0, self._x1, self._y1 = x0, y0, x1, y1

        self._outline_id = self.create_rectangle(
            x0, y0, x1, y1,
            outline="white",
            width=max(1, int(2 * self.ui_scale)),
            fill="#1a1f26"
        )

        # pino
        tx0 = x1
        ty0 = (self.h - tip_h) // 2
        tx1 = x1 + tip_w
        ty1 = ty0 + tip_h

        self._tip_id = self.create_rectangle(
            tx0, ty0, tx1, ty1,
            outline="white",
            width=max(1, int(2 * self.ui_scale)),
            fill="#1a1f26"
        )

        # barras internas (5)
        bars = 5
        gap = int(3 * self.ui_scale)
        inner_pad = int(4 * self.ui_scale)

        ix0, iy0 = x0 + inner_pad, y0 + inner_pad
        ix1, iy1 = x1 - inner_pad, y1 - inner_pad

        inner_w = ix1 - ix0
        bar_w = (inner_w - gap * (bars - 1)) / bars

        self._bar_ids = []
        for i in range(bars):
            bx0 = ix0 + i * (bar_w + gap)
            bx1 = bx0 + bar_w
            bid = self.create_rectangle(
                bx0, iy0, bx1, iy1,
                outline="",
                fill="#30363d"
            )
            self._bar_ids.append(bid)

        # ✅ raio central (bem visível) - começa escondido
        self._bolt_id = self._create_center_bolt(x0, y0, x1, y1)
        self.itemconfigure(self._bolt_id, state="hidden")
        self._bolt_visible = False

        # texto
        self._text_id = self.create_text(
            (x0 + x1) // 2, y1 + int(10 * self.ui_scale),
            text="Bat: -- %",
            fill="white",
            font=("Arial", max(8, int(10 * self.ui_scale)), "bold"),
            anchor="n"
        )

    def _create_center_bolt(self, x0, y0, x1, y1):
        """
        Raio grande no centro do corpo (parecido com o ícone referência).
        """
        pad = int(10 * self.ui_scale)
        left = x0 + pad
        right = x1 - pad
        top = y0 + pad
        bottom = y1 - pad

        cx = (left + right) / 2
        cy = (top + bottom) / 2

        bw = (right - left) * 0.44  # largura
        bh = (bottom - top) * 1.9   # altura

        pts = [
            (cx - 0.10*bw, cy - 0.50*bh),
            (cx + 0.30*bw, cy - 0.50*bh),
            (cx + 0.02*bw, cy - 0.10*bh),
            (cx + 0.22*bw, cy - 0.10*bh),
            (cx - 0.30*bw, cy + 0.50*bh),
            (cx - 0.05*bw, cy + 0.10*bh),
            (cx - 0.25*bw, cy + 0.10*bh),
        ]
        flat = [v for xy in pts for v in xy]

        return self.create_polygon(
            *flat,
            fill="black",
            outline="white",
            width=max(1, int(2 * self.ui_scale)),
         )

    # -------------------------
    # atualização por %
    # -------------------------
    def _batper_to_bars(self, per):
        if per >= 90: return 5
        if per >= 70: return 4
        if per >= 50: return 3
        if per >= 40: return 2
        if per >= 20: return 1
        return 0

    def set_batcharge(self, bat_per):
        if bat_per is None:
            return
        try:
            per = float(bat_per)
        except Exception:
            return

        self.batper = per
        n_bars = self._batper_to_bars(per)

        if n_bars >= 4:
            color = "#8ac926"
        elif n_bars >= 2:
            color = "#ffca3a"
        else:
            color = "#ff595e"

        for i, bid in enumerate(self._bar_ids):
            self.itemconfig(bid, fill=(color if i < n_bars else "#30363d"))

        self.itemconfig(self._text_id, text=f"Bat: {per:3.0f} %")

        # garante o raio por cima das barras
        if self._bolt_id:
            self.tag_raise(self._bolt_id)

    # -------------------------
    # atualização APENAS por status/cand
    # -------------------------
    def set_status(self, cand: str):
        """
        Considera somente:
            cand == "discharging" -> esconde raio
            cand == "charging"    -> mostra raio
            else                  -> mantém estado anterior
        """
        s = (cand or "").strip().lower()
        self.status = s or "unknown"

        if not self._bolt_id:
            return

        if s == "discharging":
            self._bolt_visible = False
            self.itemconfigure(self._bolt_id, state="hidden")

        elif s == "charging":
            self._bolt_visible = True
            self.itemconfigure(self._bolt_id, state="normal")
            self.tag_raise(self._bolt_id)

        else:
            # mantém estado anterior
            self.itemconfigure(self._bolt_id, state=("normal" if self._bolt_visible else "hidden"))
            if self._bolt_visible:
                self.tag_raise(self._bolt_id)

    def set_battery(self, bat_per=None, cand=None):
        """
        Conveniência:
          - bat_per: % da bateria
          - cand: status ('charging'/'discharging'/outros)
        """
        if bat_per is not None:
            self.set_batcharge(bat_per)
        if cand is not None:
            self.set_status(cand)

class IMUWidget(tk.Canvas):
    """
    Widget IMU:
      - Barras horizontais para Ax e Ay (m/s²) à ESQUERDA
      - Gauge semicircular para Gz (deg/s) à DIREITA

    Use set_values(ax, ay, gz) para atualizar.
    """
    def __init__(self, master, width=260, height=180, ui_scale=1.0, **kw):
        self.ui_scale = float(ui_scale)
        w = int(width * self.ui_scale)
        h = int(height * self.ui_scale)

        super().__init__(master, width=w, height=h,
                         highlightthickness=0,
                         bg=master.cget("bg"), **kw)

        self.w = w
        self.h = h

        # limites de escala (ajusta se quiser)
        self.max_ax = 5.0    # m/s²
        self.max_ay = 5.0    # m/s²
        self.max_gz = 300.0  # deg/s

        # IDs de desenho
        self._ax_bar = None
        self._ay_bar = None
        self._gz_pointer = None
        self._ax_val_text = None
        self._ay_val_text = None
        self._gz_val_text = None

        # parâmetros que vamos reutilizar no set_values
        self.bar_cx = None
        self.bar_width = None
        self.bar_height = None
        self.y_ax = None
        self.y_ay = None

        self.gauge_cx = None
        self.gauge_cy = None
        self.gauge_r  = None

        self._build_static()

    def _build_static(self):
        self.delete("all")

        # --- Título ---
        self.create_text(
            self.w // 2, 4,
            text="IMU (Ax, Ay, Gz)",
            fill="white",
            font=("Arial", int(10*self.ui_scale), "bold"),
            anchor="n"
        )

        # =========================
        #  BARRAS AX / AY (ESQUERDA)
        # =========================
        # centro das barras no lado esquerdo do canvas
        self.bar_cx = int(self.w * 0.25)
        self.bar_width  = int(self.w * 0.25)       # metade pra cada lado
        self.bar_height = int(12 * self.ui_scale)

        self.y_ax = int(30 * self.ui_scale)
        self.y_ay = int(70 * self.ui_scale)

        # Ax
        self.create_text(
            int(10 * self.ui_scale), self.y_ax + self.bar_height//2,
            text="Ax",
            fill="white",
            font=("Arial", int(9*self.ui_scale), "bold"),
            anchor="w"
        )
        self.create_rectangle(
            self.bar_cx - self.bar_width, self.y_ax,
            self.bar_cx + self.bar_width, self.y_ax + self.bar_height,
            outline="white"
        )
        self._ax_bar = self.create_rectangle(
            self.bar_cx, self.y_ax,
            self.bar_cx, self.y_ax + self.bar_height,
            fill="#5ad",
            outline=""
        )
        self._ax_val_text = self.create_text(
            int(10 * self.ui_scale),
            self.y_ax + self.bar_height + int(12*self.ui_scale),
            text="Ax: 0.00 m/s²",
            fill="white",
            font=("Arial", int(9*self.ui_scale)),
            anchor="w"
        )

        # Ay
        self.create_text(
            int(10 * self.ui_scale), self.y_ay + self.bar_height//2,
            text="Ay",
            fill="white",
            font=("Arial", int(9*self.ui_scale), "bold"),
            anchor="w"
        )
        self.create_rectangle(
            self.bar_cx - self.bar_width, self.y_ay,
            self.bar_cx + self.bar_width, self.y_ay + self.bar_height,
            outline="white"
        )
        self._ay_bar = self.create_rectangle(
            self.bar_cx, self.y_ay,
            self.bar_cx, self.y_ay + self.bar_height,
            fill="#fa5",
            outline=""
        )
        self._ay_val_text = self.create_text(
            int(10 * self.ui_scale),
            self.y_ay + self.bar_height + int(12*self.ui_scale),
            text="Ay: 0.00 m/s²",
            fill="white",
            font=("Arial", int(9*self.ui_scale)),
            anchor="w"
        )

        # =========================
        #  Gz GAUGE (DIREITA)
        # =========================
        # centro do gauge no lado direito
        self.gauge_cx = int(self.w * 0.75)
        # verticalmente alinhado mais ou menos no meio entre Ax e Ay
        self.gauge_cy = int((self.y_ax + self.y_ay) / 2 + 35 * self.ui_scale)

        # raio limitado para caber na altura do canvas
        self.gauge_r  = int(min(self.h * 0.3, self.w * 0.22))

        # arco semicircular
        self.create_arc(
            self.gauge_cx - self.gauge_r,
            self.gauge_cy - self.gauge_r,
            self.gauge_cx + self.gauge_r,
            self.gauge_cy + self.gauge_r,
            start=-45,          # começa abaixo da direita
            extent=90,          # vai até acima da direita
            style=tk.ARC,
            outline="white",
            width=int(2*self.ui_scale)
        )


        # ponteiro inicial (0° = direita)
        self._gz_pointer = self.create_line(
            self.gauge_cx, self.gauge_cy,
            self.gauge_cx + self.gauge_r,
            self.gauge_cy,
            width=int(3*self.ui_scale),
            fill="#8ac926"
        )

        self.create_text(
            self.gauge_cx,
            self.gauge_cy + self.gauge_r + int(4*self.ui_scale),
            text="Gz (deg/s)",
            fill="white",
            font=("Arial", int(9*self.ui_scale), "bold"),
            anchor="n"
        )
        self._gz_val_text = self.create_text(
            self.gauge_cx,
            self.gauge_cy + self.gauge_r + int(18*self.ui_scale),
            text="Gz: 0.00",
            fill="white",
            font=("Arial", int(9*self.ui_scale)),
            anchor="n"
        )

    def _norm(self, value, max_abs):
        if not math.isfinite(value):
            return 0.0
        v = max(-max_abs, min(max_abs, value))
        return v / max_abs

    def set_values(self, ax, ay, gz):
        """Atualiza barras e gauge."""
        """Atualiza barras e gauge."""
        # --- Ax ---
        ax_norm = self._norm(ax, self.max_ax)  # -1..1
        cx = int(90 * self.ui_scale)
        bar_width = int(90 * self.ui_scale)
        y_ax = int(30 * self.ui_scale)
        bar_height = int(12 * self.ui_scale)

        ax_x0 = cx
        ax_x1 = cx + int(ax_norm * bar_width)
        if ax_x1 < ax_x0:
            ax_x0, ax_x1 = ax_x1, ax_x0

        self.coords(self._ax_bar, ax_x0, y_ax, ax_x1, y_ax + bar_height)
        self.itemconfigure(self._ax_val_text, text=f"Ax: {ax:6.2f} m/s²")

        # --- Ay ---
        ay_norm = self._norm(ay, self.max_ay)
        y_ay = int(70 * self.ui_scale)

        ay_x0 = cx
        ay_x1 = cx + int(ay_norm * bar_width)
        if ay_x1 < ay_x0:
            ay_x0, ay_x1 = ay_x1, ay_x0

        self.coords(self._ay_bar, ay_x0, y_ay, ay_x1, y_ay + bar_height)
        self.itemconfigure(self._ay_val_text, text=f"Ay: {ay:6.2f} m/s²")

        # --- Gz gauge ---
        gz_norm = self._norm(gz, self.max_gz)  # -1..1

        # ponteiro: 0° = direita; + = CCW (cima)
        angle_span = 45.0                      # graus pra cada lado
        angle_deg = 0.0 + gz_norm * angle_span # -45..+45 em torno da direita
        ang_rad = math.radians(angle_deg)

        x_end = self.gauge_cx + self.gauge_r * math.cos(ang_rad)
        y_end = self.gauge_cy - self.gauge_r * math.sin(ang_rad)

        self.coords(self._gz_pointer, self.gauge_cx, self.gauge_cy, x_end, y_end)
        self.itemconfigure(self._gz_val_text, text=f"Gz: {gz:7.2f}")

class XVFWidget(tk.Frame):
    """
    Pequeno painel XVF3800:
      - Bússola + seta com DOA (à esquerda)
      - Textos (DoA, energia, ruído, confiança, fala, eventos, energias) à direita

    Agora o gráfico de DOA está em -180..180, com 0° apontando para cima (frente).
    """
    def __init__(self, master, width=260, height=220, ui_scale=1.0, **kw):
        super().__init__(master, **kw)
        self.ui_scale = float(ui_scale)
        self.w = int(width * self.ui_scale)
        self.h = int(height * self.ui_scale)

        # Garantir fundo consistente
        if "bg" not in kw:
            self.configure(bg=master.cget("bg"))
        self_bg = self.cget("bg")

        # Layout: 2 colunas -> canvas (0), textos (1)
        self.grid_columnconfigure(0, weight=0)
        self.grid_columnconfigure(1, weight=1)

        # ---------------- CÍRCULO DOA (ESQUERDA) ----------------
        self.canvas_size = int(150 * self.ui_scale)
        self.canvas = tk.Canvas(
            self,
            width=self.canvas_size,
            height=self.canvas_size,
            bg=self_bg,
            highlightthickness=0,
        )
        self.canvas.grid(row=0, column=0, rowspan=8, padx=(4, 2), pady=4, sticky="n")

        self.cx = self.canvas_size // 2
        self.cy = self.canvas_size // 2
        self.radius = int(55 * self.ui_scale)

        self.arrow_id = None
        self._draw_compass_base()

        # ---------------- TEXTOS (DIREITA) ----------------
        txt_frame = tk.Frame(self, bg=self_bg)
        txt_frame.grid(row=0, column=1, rowspan=8, padx=(4, 6), pady=4, sticky="nw")
        for c in range(1):
            txt_frame.grid_columnconfigure(c, weight=1)

        r = 0
        self.lbl_title = tk.Label(
            txt_frame,
            text="XVF3800 DOA",
            fg="white",
            bg=self_bg,
            font=("Arial", int(10*self.ui_scale), "bold")
        )
        self.lbl_title.grid(row=r, column=0, sticky="w", pady=(0, 4))

        r += 1
        self.lbl_doa = tk.Label(
            txt_frame,
            text="DoA: ---",
            fg="white",
            bg=self_bg,
            font=("Arial", int(9*self.ui_scale)),
        )
        self.lbl_doa.grid(row=r, column=0, sticky="w", pady=1)

        r += 1
        self.lbl_energy = tk.Label(
            txt_frame,
            text="Energia(auto): --- | Thr: ---",
            fg="white",
            bg=self_bg,
            font=("Arial", int(9*self.ui_scale)),
        )
        self.lbl_energy.grid(row=r, column=0, sticky="w", pady=1)

        r += 1
        self.lbl_conf = tk.Label(
            txt_frame,
            text="Conf: ---",
            fg="white",
            bg=self_bg,
            font=("Arial", int(9*self.ui_scale)),
        )
        self.lbl_conf.grid(row=r, column=0, sticky="w", pady=1)

        r += 1
        self.lbl_noise = tk.Label(
            txt_frame,
            text="Ruído: --- | Thr auto: ---",
            fg="white",
            bg=self_bg,
            font=("Arial", int(9*self.ui_scale)),
        )
        self.lbl_noise.grid(row=r, column=0, sticky="w", pady=1)

        r += 1
        self.lbl_speech = tk.Label(
            txt_frame,
            text="Fala: ---",
            fg="white",
            bg=self_bg,
            font=("Arial", int(9*self.ui_scale)),
        )
        self.lbl_speech.grid(row=r, column=0, sticky="w", pady=1)

        r += 1
        self.lbl_events = tk.Label(
            txt_frame,
            text="Eventos: ---",
            fg="white",
            bg=self_bg,
            font=("Arial", int(9*self.ui_scale)),
        )
        self.lbl_events.grid(row=r, column=0, sticky="w", pady=1)

    # --------------------------------------------------------
    # Helpers de conversão de ângulo
    # --------------------------------------------------------

    def _centered_to_canvas_rad(self, doa_centered_deg: float) -> float:
        """
        Converte ângulo centralizado (-180..180, 0 = frente) para
        ângulo em radianos no canvas, com 0° = direita, 90° = cima.
        Mapeamento: 0° (frente) -> cima (90° no canvas).
        """
        doa = -float(doa_centered_deg)   # <<< AQUI ESTÁ A CORREÇÃO

        return math.radians(float(doa))  #

    # --------------------------------------------------------
    # Desenho da bússola DOA
    # --------------------------------------------------------
    def _draw_compass_base(self):
        self.canvas.delete("all")
        # Círculo externo
        self.canvas.create_oval(
            self.cx - self.radius,
            self.cy - self.radius,
            self.cx + self.radius,
            self.cy + self.radius,
            outline="white",
            width=1,
        )

        # Marcações principais no sistema centralizado:
        #  0°   = frente (para cima)
        # +90°  = esquerda
        # -90°  = direita
        # ±180° = atrás (para baixo)
        ticks = [                                             # <<< ALTERADO
            (0, "0°"),   # direita
            (90,   "-90°"),     # frente
            (180, "±180°"),   # esquerda
            (-90, " +90°"),  # atrás
        ]
        for doa_c, label in ticks:                            # <<< ALTERADO
            rad = self._centered_to_canvas_rad(doa_c)         # <<< ALTERADO

            xo = self.cx + self.radius * math.cos(rad)
            yo = self.cy - self.radius * math.sin(rad)
            xi = self.cx + (self.radius - 6) * math.cos(rad)
            yi = self.cy - (self.radius - 6) * math.sin(rad)
            self.canvas.create_line(xi, yi, xo, yo, fill="white", width=1)

            lx = self.cx + (self.radius + 10) * math.cos(rad)
            ly = self.cy - (self.radius + 10) * math.sin(rad)
            self.canvas.create_text(
                lx, ly,
                text=label,
                fill="white",
                font=("Arial", int(7*self.ui_scale))
            )

        self.canvas.create_text(
            self.cx,
            self.cy,
            text="DOA",
            fill="white",
            font=("Arial", int(8*self.ui_scale), "bold"),
        )

    def _draw_arrow(self, doa_centered_deg: float, confidence: float):
        """
        Desenha seta para um DoA já centralizado (-180..180),
        com 0° = frente (para cima).
        """
        if self.arrow_id is not None:
            self.canvas.delete(self.arrow_id)

        # opcional: clamp só para garantir que não passe muito de -180/180
        doa_centered_deg = max(-180.0, min(180.0, float(doa_centered_deg)))  # <<< ALTERADO
        rad = self._centered_to_canvas_rad(doa_centered_deg)                 # <<< ALTERADO
        r_arrow = self.radius - 10

        x_end = self.cx + r_arrow * math.cos(rad)
        y_end = self.cy - r_arrow * math.sin(rad)

        # cor de acordo com confiança (mesma lógica de antes)
        if confidence >= 0.5:
            color = "green"
        elif confidence >= 0.2:
            color = "orange"
        else:
            color = "gray"

        self.arrow_id = self.canvas.create_line(
            self.cx,
            self.cy,
            x_end,
            y_end,
            arrow=tk.LAST,
            width=3,
            fill=color,
        )

    # --------------------------------------------------------
    # API pública: receber dados da telemetria
    # --------------------------------------------------------
    def set_data(self, d: Dict[str, Any]):
        """
        Atualiza painel com o dict vindo da telemetria:
          - doa_deg, smoothed_doa_deg, confidence, energy,
            energy_threshold, speech_detected, noise_mean,
            noise_threshold_auto, energies, events, ...
        """
        if not d:
            return

        # NÃO usar "or" porque doa=0 é válido e seria ignorado
        doa_raw = d.get("smoothed_doa_deg")                      # <<< ALTERADO
        if doa_raw is None:                                      # <<< ALTERADO
            doa_raw = d.get("doa_deg")                           # <<< ALTERADO

        conf = float(d.get("confidence", 0.0))
        energy = float(d.get("energy", 0.0))
        thr = float(d.get("energy_threshold", 0.0))
        noise_mean = d.get("noise_mean", None)
        thr_auto = d.get("noise_threshold_auto", None)
        speech = bool(d.get("speech_detected", False))
        events = d.get("events", [])
        energies = d.get("energies", [])
        
        if doa_raw is not None:                                  # <<< ALTERADO
            doa_raw = float(doa_raw)
            self._draw_arrow(doa_raw, conf)                 # <<< ALTERADO
            self.lbl_doa.config(text=f"DoA: {doa_raw:6.2f}°")
        else:
            self.lbl_doa.config(text="DoA: ---")

        self.lbl_energy.config(
            text=f"Energia(auto): {energy:.0f} | Thr: {thr:.0f}"
        )

        if conf >= 0.5:
            nivel = "ALTA"
        elif conf >= 0.2:
            nivel = "MÉDIA"
        else:
            nivel = "BAIXA"
        self.lbl_conf.config(text=f"Conf: {conf:.2f} ({nivel})")

        noise_txt = f"{noise_mean:.0f}" if noise_mean is not None else "---"
        thr_auto_txt = f"{thr_auto:.0f}" if thr_auto is not None else "---"
        self.lbl_noise.config(
            text=f"Ruído: {noise_txt} | Thr auto: {thr_auto_txt}"
        )

        self.lbl_speech.config(
            text=f"Fala: {'SIM' if speech else 'não'}"
        )

        if events:
            self.lbl_events.config(text="Eventos: " + ", ".join(events))
        else:
            self.lbl_events.config(text="Eventos: ---")

# ==========================
# SFTP helper (para YAML)
# ==========================
class RemoteYAML:
    def __init__(self, host, user, password, path):
        self.host = host
        self.user = user
        self.password = password
        self.path = path

    def _connect(self):
        if paramiko is None:
            raise RuntimeError("paramiko não instalado no PC. pip install paramiko")
        cli = paramiko.SSHClient()
        cli.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        cli.connect(self.host, username=self.user, password=self.password, timeout=4)
        sftp = cli.open_sftp()
        return cli, sftp

    def load(self):
        cli, sftp = self._connect()
        try:
            with sftp.open(self.path, "r") as f:
                data = yaml.safe_load(f.read()) or {}
            if not isinstance(data, dict):
                data = {}
            return data
        finally:
            sftp.close(); cli.close()

    def save(self, data: dict):
        cli, sftp = self._connect()
        try:
            txt = yaml.safe_dump(data, allow_unicode=True, sort_keys=False)
            with sftp.open(self.path, "w") as f:
                f.write(txt)
        finally:
            sftp.close(); cli.close()

# =c=========================
# Conversoes
# ==========================


class MapTF:
    """
    Conversões padronizadas (ROS-friendly):
    - mundo (map): metros, x forward, y left
    - grid: (r,c) com r para baixo, c para direita
    - canvas: pixels com y para baixo

    +Y (esquerda)
           ↑
           |
           |
           ●───→ +X (frente)  ← 0°
          robô
    """
    def __init__(self,canvas_w_px, canvas_h_px, world_w_m, world_h_m, grid_res_m,x_m,y_m,yaw_deg):


        self.canvas_w_px = int(canvas_w_px)
        self.canvas_h_px = int(canvas_h_px)
        self.world_w_m = float(world_w_m)
        self.world_h_m = float(world_h_m)
        self.grid_res_m = float(grid_res_m)
        self.grid_w, self.grid_h, self.cell_to_px, self.meter_to_px = self.compute_scales(
            self.canvas_w_px, self.canvas_h_px,
            self.world_w_m, self.world_h_m,
            self.grid_res_m
        )

        # origem do mundo no centro do canvas
        self.origin_px = (self.canvas_w_px * 0.5, self.canvas_h_px * 0.5)
        self.lidar_x = float(x_m)
        self.lidar_y = float(y_m)
        self.lidar_yaw_deg = float(yaw_deg)
        self.DEBUG_RAY = False
        self.DEBUG_RAY_PERIOD_S = 0.5
        self.DEBUG_RAY_SAMPLE_DEG = [0, 90, 180, 270]  # começa só com os principais

    def ray_end_world(self, pose, ang_deg, dist_m):
        # pose=(x0,y0,th_rad), ang_deg relativo ao robô/lidar (0=frente), dist_m em metros
        x0, y0, th = float(pose[0]), float(pose[1]), float(pose[2])
        ang_deg = float(ang_deg)
        dist_m = float(dist_m)

        # ---------------------------
        # DEBUG / LOG (throttle + sample)
        # ---------------------------
        dbg = bool(getattr(self, "DEBUG_RAY", False))
        if dbg:
            import time, math
            now = time.time()

            # throttle (a cada 0.5s)
            last = float(getattr(self, "_dbg_ray_last_ts", 0.0))
            if (now - last) > float(getattr(self, "DEBUG_RAY_PERIOD_S", 0.50)):
                self._dbg_ray_last_ts = now
                self._dbg_ray_count = int(getattr(self, "_dbg_ray_count", 0)) + 1

            # amostra só alguns ângulos “chave” (evita spam)
            sample = set(getattr(self, "DEBUG_RAY_SAMPLE_DEG", [0, 90, 180, 270, 45, 135, 225, 315]))
            do_print = (int(round(ang_deg)) % 360) in sample

            if do_print:
                # extrínsecos
                lx = float(getattr(self, "lidar_x", 0.0))
                ly = float(getattr(self, "lidar_y", 0.0))
                lyaw_deg = float(getattr(self, "lidar_yaw_deg", 0.0))

                th_deg = math.degrees(th)

                # ---- seus termos (como você pretende combinar) ----
                # esperado: a_world = th + radians(ang_deg + lidar_yaw_deg)
                a_world_deg = (th_deg + (ang_deg + lyaw_deg)) % 360.0
                a_world_rad = math.radians(a_world_deg)

                # origem lidar no mundo
                try:
                    xL0, yL0 = self.body_to_world(lx, ly, (x0, y0, th))
                except Exception:
                    xL0, yL0 = x0, y0

                # fallback trig puro (usando a_world acima)
                x_fb = xL0 + dist_m * math.cos(a_world_rad)
                y_fb = yL0 + dist_m * math.sin(a_world_rad)

                # (OBS) aqui, embaixo, você vai calcular o "x_end,y_end" REAL do seu ray_end_world
                # então a gente loga ambos (real e fallback) e o delta.

        # ---------------------------
        # SUA IMPLEMENTAÇÃO REAL
        # ---------------------------
        # >>> coloque aqui seu cálculo real, por exemplo:
        # xL0, yL0 = self.body_to_world(self.lidar_x, self.lidar_y, pose)
        # a = th + math.radians(ang_deg + self.lidar_yaw_deg)
        # x_end = xL0 + dist_m * math.cos(a)
        # y_end = yL0 + dist_m * math.sin(a)

        # EXEMPLO (substitua pelo seu real):
        import math
        try:
            xL0, yL0 = self.body_to_world(float(getattr(self, "lidar_x", 0.0)),
                                        float(getattr(self, "lidar_y", 0.0)),
                                        (x0, y0, th))
        except Exception:
            xL0, yL0 = x0, y0

        a = th + math.radians(ang_deg + float(getattr(self, "lidar_yaw_deg", 0.0)))
        x_end = xL0 + dist_m * math.cos(a)
        y_end = yL0 + dist_m * math.sin(a)

        # ---------------------------
        # PRINT FINAL (comparativo)
        # ---------------------------
        if dbg:
            import math
            # se a parte de cima não rodou (não era sample), não printa
            sample = set(getattr(self, "DEBUG_RAY_SAMPLE_DEG", [0, 90, 180, 270, 45, 135, 225, 315]))
            if (int(round(ang_deg)) % 360) in sample:
                # recomputa coisas mínimas pra não depender do bloco anterior
                lx = float(getattr(self, "lidar_x", 0.0))
                ly = float(getattr(self, "lidar_y", 0.0))
                lyaw_deg = float(getattr(self, "lidar_yaw_deg", 0.0))
                th_deg = math.degrees(th)
                a_world_deg = (th_deg + (ang_deg + lyaw_deg)) % 360.0

                # origem lidar world de novo (mantém consistência)
                try:
                    xL0_dbg, yL0_dbg = self.body_to_world(lx, ly, (x0, y0, th))
                except Exception:
                    xL0_dbg, yL0_dbg = x0, y0

                x_fb = xL0_dbg + dist_m * math.cos(math.radians(a_world_deg))
                y_fb = yL0_dbg + dist_m * math.sin(math.radians(a_world_deg))

                dx = x_end - x_fb
                dy = y_end - y_fb

                print(
                    "[ray_end_world DBG]"
                    f" th={th_deg:+.1f}deg"
                    f" ang_rel={ang_deg:+.1f}deg"
                    f" lidar_yaw={lyaw_deg:+.1f}deg"
                    f" -> a_world={a_world_deg:+.1f}deg"
                    f" dist={dist_m:.2f}m"
                    f" L0=({xL0_dbg:+.3f},{yL0_dbg:+.3f})"
                    f" end=({x_end:+.3f},{y_end:+.3f})"
                    f" fb=({x_fb:+.3f},{y_fb:+.3f})"
                    f" d=({dx:+.3f},{dy:+.3f})"
                )

        return x_end, y_end
 
    def body_to_world(self, x_b, y_b, pose):
        x, y, th = pose  # th em rad
        c, s = math.cos(th), math.sin(th)
        x_w = x + c*x_b - s*y_b
        y_w = y + s*x_b + c*y_b
        return x_w, y_w

    def meters_to_px(self, x_m, y_m):
        ox, oy = self.origin_px
        return (ox + x_m * self.meter_to_px, oy - y_m * self.meter_to_px)

    def px_to_meters(self, px_x, px_y):
        ox, oy = self.origin_px
        return ((px_x - ox) / self.meter_to_px, (oy - px_y) / self.meter_to_px)
    def cell_to_meters(self, r: int, c: int):
        c0 = self.grid_w * 0.5
        r0 = self.grid_h * 0.5
        x_m = (c - c0) * self.grid_res_m
        y_m = (r0 - r) * self.grid_res_m
        return x_m, y_m
    def meters_to_cell(self, x_m, y_m):
        # grid centrado (0,0 no meio)
        c0 = self.grid_w * 0.5
        r0 = self.grid_h * 0.5
        c = int(c0 + (x_m / self.grid_res_m))
        r = int(r0 - (y_m / self.grid_res_m))
        r = max(0, min(self.grid_h - 1, r))
        c = max(0, min(self.grid_w - 1, c))
        return r, c
    def compute_scales(self,canvas_w_px, canvas_h_px, world_w_m, world_h_m, grid_res_m):
        grid_w_cells = int(round(world_w_m / grid_res_m))
        grid_h_cells = int(round(world_h_m / grid_res_m))

        cell_to_px_w = canvas_w_px / max(1, grid_w_cells)
        cell_to_px_h = canvas_h_px / max(1, grid_h_cells)

        cell_to_px = min(cell_to_px_w, cell_to_px_h)  # mantém aspecto e cabe no canvas
        meter_to_px = cell_to_px / grid_res_m

        return grid_w_cells, grid_h_cells, cell_to_px, meter_to_px

    def on_calibration_update(self, cfg):
        self.cfg = cfg


# ==========================
# App GUI PC
# ==========================
class AppPC:
    def __init__(self, root,ip):
        self.root = root
        self.root.title("TurboPi - GUI no PC (ZMQ)")

        # Voice agent (Claude) no PC
        base_dir = Path(__file__).resolve().parent.parent
        self.voice_agent_script = base_dir / "AI" / "pc_voice_agent_v2.py"
        self.voice_agent = VoiceAgentManager(self.voice_agent_script)
        self.voice_enabled = False

        print(f"IP Raspberry {ip}")
        self.link = RobotLink(ip)
        self.link.start()
        self.raspberry_ip = ip
        self.remote_yaml = RemoteYAML(ip, PI_SSH_USER, PI_SSH_PASS, PI_CFG_PATH)

        style = ttk.Style(self.root)
        style.configure(
            "Compact.TButton",
            padding=(4, 2),   # (horizontal, vertical)
            font=("Arial", 9)
        )
        try:
            style.theme_use("clam")
        except Exception:
            pass
        # estado GUI/pose
        self.odo_x = 0.0
        self.odo_y = 0.0
        self.odo_theta_deg = 0.0
        self.odo_theta_rad = 0.0

        self.distance_value = None

        # imagens Tk
        self._photo_cam = None
        self._photo_det = None
        self._ogm_photo = None
        # items canvas
        self._cv_robot_dot = None
        self._cv_robot_ln  = None
        self._cv_robot_id  = None
        self._cv_path_id   = None
        self._cv_lidar_id  = None
        self._cv_goal_id   = None
        self._cv_goal_label_id = None
        self._cv_target_id = None
        self._cv_sonar_sector_id = None
        self._cv_sonar_center_id = None
        self._cv_obstacle_id = None

        # flags
        self.enable_move = True
        self.enable_explore = False
        self.enable_scan = False
        # flags do PC
        self.enable_scan = False
        self.enable_move = False
        self.enable_explore = False
        self.enable_dockreturn = False
        self.enable_mic = True
        self.enable_beep = False

        self.led_color_seted = "off"
        self.dynamic_map_layer = None
        # ---- Lista mostrada na GUI ----
        self.led_options = [
            "Vermelho","Verde","Azul","Branco","Amarelo",
            "Roxo","Ciano","Laranja","Rosa",
            "Arco Iris","Piscando","Off"
        ]
        # buffers
        self.path_pts_world = []
        self.path_planned = None
        self.goal_cell = None
        self.occ_prob = None
        self.write_s = None

        self._last_occ_draw = 0.0
        self._last_joy_send = 0.0
        self._try_load_cfg_once()

        self._build_ui()

        # inicializa estado do movimento (enable_move=True) e sincroniza com o Pi
        if self.enable_move:
            # assumindo que o robot_server inicia com movimento DESABILITADO
            self.link.send_cmd("toggle_move", {})
            self.link.send_voice_agent(
                commands_v2=[{"type":"toggle_move","payload":{"True":"True"}}],
                response_text="Movimento habilitado.",
                transcribed_text="acende a luz",
                llm_was_called=True,
                response_time_ms=250
)
            self.write_status("🔓 Movimento habilitado (enable_move=True).")

        # inicia voz do Raspbot automaticamente
        self.toggle_voice(auto=True)

        self.batt_widget = BatteryWidget(self.root, width=160, height=70, ui_scale=getattr(self, "ui_scale", 1.0))
        # coloca no canto superior direito
        self.batt_widget.place(relx=1.0, rely=0.0, x=-10, y=10, anchor="ne")

        self.root.after(50, self.update_from_telem)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)  # captura clique no X

   # ---------------- UI ----------------
    def _build_ui(self):
        # ===== menu completo =====
        menubar = tk.Menu(self.root)
        self.root.config(menu=menubar)
        menubar.add_command(label="Configuração", command=self.open_config)
        menubar.add_command(label="Adicionar Usuário", command=self.open_add_user)
        menubar.add_command(label="Help", command=self.open_help)

        # ===== grid root =====
        self.root.grid_rowconfigure(0, weight=0)
        self.root.grid_rowconfigure(1, weight=0)
        self.root.grid_rowconfigure(2, weight=0)
        self.root.grid_rowconfigure(3, weight=0)

        # status
        self.status_text = tk.Text(self.root, height=3, wrap="word")
        self.status_text.grid(row=0, column=0, columnspan=8, sticky="nsew", padx=5, pady=3)

        # centro (mapa + 2 cams)
        center = tk.Frame(self.root)
        center.grid(row=1, column=0, columnspan=3, sticky="nsew", pady=0)
        center.grid_columnconfigure((0,1,2), weight=1)

        # mapa
        center_panel = tk.Frame(center, bd=1, relief="ridge", padx=8, pady=8)
        center_panel.grid(row=0, column=0, sticky="n")
        self.canvas_map = tk.Canvas(center_panel, width=self.canvas_w_px, height=self.canvas_h_px,
                                    bg="#0f1216", highlightthickness=1, highlightbackground="#333")
        self.canvas_map.pack()
        self.canvas_map.bind("<Button-1>", self.on_click_map)

        # cams
        self.label_cam1 = tk.Label(center, bg="black")
        self.label_cam1.grid(row=0, column=1, padx=8, pady=4, sticky="n")


        # bottom
        bottom = tk.Frame(self.root)
        bottom.grid(row=3, column=0, columnspan=8, sticky="nsew", padx=6, pady=(0,5))
        bottom.grid_columnconfigure(0, weight=0)
        bottom.grid_columnconfigure(1, weight=0, minsize=10)
        bottom.grid_columnconfigure(2, weight=0)

        # joysticks
        left_panel = tk.Frame(bottom)
        left_panel.grid(row=0, column=0, sticky="nw", padx=(0,5))

        joy_panel = tk.Frame(left_panel)
        joy_panel.grid(row=0, column=0, sticky="nw")

        self.joy1 = Joystick(joy_panel, size=260, radius=110, knob_size=18, callback=self.joystick_pan_tilt)
        self.joy1.grid(row=0, column=0, padx=(0,4), pady=4, sticky="nw")

        self.joy2 = Joystick(joy_panel, size=260, radius=110, knob_size=18, callback=self.joystick_move)
        self.joy2.grid(row=0, column=1, padx=(4,0), pady=4, sticky="nw")

        controls_row = tk.Frame(left_panel)
        controls_row.grid(row=1, column=0, sticky="w", pady=(2,0))

        # texto inicial consistente com self.enable_move
        self.move_status_var = tk.StringVar(
            value="Moving" if self.enable_move else "Parado"
        )

        self.toggle_mov_btn = tk.Button(
            controls_row,
            text="Stop Moving" if self.enable_move else "Start Moving",
            command=self.toggle_move
        )
        self.toggle_mov_btn.grid(row=0, column=0, padx=(0,10), sticky="w")
  
        self.toggle_exp_btn = tk.Button(controls_row, text="Start Exploration", command=self.toggle_explore)
        self.toggle_exp_btn.grid(row=0, column=5, padx=(0,10), sticky="w")

        self.Scan_btn = tk.Button(controls_row, text="Start Scan", command=self.toggle_scan)
        self.Scan_btn.grid(row=0, column=10, padx=(0,10), sticky="w")

        self.Dock_btn = tk.Button(controls_row, text="Dock Return ", command=self.toggle_dock)
        self.Dock_btn.grid(row=0, column=15, padx=(0,10), sticky="w")

        self.move_status_lbl = tk.Label(controls_row, textvariable=self.move_status_var, font=("Arial",11,"bold"))
        self.move_status_lbl.grid(row=0, column=1, sticky="w")

        # LEDs checklist

        # ===== Coluna direita do left_panel: stack (Caminho + LEDs) =====
        right_stack = tk.Frame(left_panel)
        right_stack.grid(row=0, column=1, rowspan=2, sticky="ne", padx=(10,0))
        right_stack.grid_columnconfigure(0, weight=1)

        # ===== Card: Caminho =====
        path_panel = tk.LabelFrame(right_stack, text="Caminho", padx=8, pady=8)
        path_panel.grid(row=0, column=0, sticky="new", pady=(0,6))  # gap pequeno aqui
       
        # Vars (valores iniciais)
        self.path_dist_var = tk.DoubleVar(value=0.00)   # metros
        self.path_yaw_var  = tk.DoubleVar(value=0.0)    # graus

        # Linha 0: Distância
        ttk.Label(path_panel, text="Distance (m)").grid(row=0, column=0, sticky="w")
        self.path_dist_spin = ttk.Spinbox(
            path_panel,
            from_=0.00, to=50.00, increment=0.05,
            width=8,
            textvariable=self.path_dist_var
        )
        self.path_dist_spin.grid(row=0, column=1, sticky="e", padx=(8,0))

        # Linha 1: Yaw
        ttk.Label(path_panel, text="Yaw (°)").grid(row=1, column=0, sticky="w", pady=(6,0))
        self.path_yaw_spin = ttk.Spinbox(
            path_panel,
            from_=-3600.0, to=3600.0, increment=5.0,
            width=8,
            textvariable=self.path_yaw_var
        )
        self.path_yaw_spin.grid(row=1, column=1, sticky="e", padx=(8,0), pady=(6,0))

        # Linha 2: Botões
        btn_row = tk.Frame(path_panel)
        btn_row.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(10,0))
        btn_row.grid_columnconfigure(0, weight=1)
        btn_row.grid_columnconfigure(1, weight=1)

        self.btn_launch_path = ttk.Button(btn_row, text="Go", style="Compact.TButton", command=self._launch_path)
        self.btn_launch_path.grid(row=0, column=0, sticky="ew", padx=(0,6))

        self.btn_path_zero = ttk.Button(btn_row, text="Zero", style="Compact.TButton", command=lambda: self._path_set(0.0, 0.0))
        self.btn_path_zero.grid(row=0, column=1, sticky="ew", padx=(6,0))

        # Enter = lançar
        self.path_dist_spin.bind("<Return>", lambda e: self._launch_path())
        self.path_yaw_spin.bind("<Return>",  lambda e: self._launch_path())


        # ===== Card: LEDs (fica abaixo) =====
        led_panel = tk.LabelFrame(right_stack, text="LEDs", padx=8, pady=8)
        led_panel.grid(row=1, column=0, sticky="new", pady=(0,0))

        # valor atual (StringVar)
        self.led_choice = tk.StringVar(value=self.led_color_seted)

        # radiobuttons (2 colunas)
        for idx, opt in enumerate(self.led_options):
            rb = tk.Radiobutton(
                led_panel, text=opt, value=opt,
                variable=self.led_choice,
                command=lambda opt=opt: self._toggle_led(opt)
            )
            rb.grid(row=idx//2, column=idx%2, sticky="w", padx=(0,10), pady=2)

        # inicial
        self.link.send_cmd("led", {"color": self.led_color_seted})

        # direita (bússola e labels)
        right_panel = tk.Frame(bottom, bd=1, relief="ridge", padx=3, pady=3)
        right_panel.grid(row=0, column=4, sticky="ne", padx=(5,0))

        right_panel.grid_columnconfigure(0, weight=1)
        right_panel.grid_columnconfigure(1, weight=1)

        self.btn_beep = tk.Button(right_panel, text="Beep : OFF", command=self.beep_onoff)
        self.btn_beep.grid(row=0, column=0, padx=5, pady=(0,2), sticky="w")

        # Botão para ligar/desligar o agente de voz
        self.voice_btn = tk.Button(
            right_panel,
            text="Voz do Raspbot: OFF",
            command=self.toggle_voice
        )
        self.voice_btn.grid(row=0, column=1, padx=(0,10), sticky="w")


        self.fig = plt.Figure(figsize=(2.6,2.6), dpi=80)
        self.ax = self.fig.add_subplot(projection="polar")

        # 0° = direita (padrão)
        self.ax.set_theta_offset(0.0)

        # CCW positivo
        self.ax.set_theta_direction(1)

        self.ax.set_thetagrids(range(0, 360, 30))
        self.ax.set_rmax(1.0)
        self.ax.set_rticks([])
        self.ax.grid(True)

 

        self.canvas_heading = FigureCanvasTkAgg(self.fig, master=right_panel)
        self.canvas_heading.get_tk_widget().grid(row=1, column=0, columnspan=2,
                                                 sticky="nsew", padx=4, pady=(2,6))
        self._needle = None

        self.lbl_heading = tk.Label(right_panel, text="YAW: --.-°", font=("Arial",11))
        self.lbl_heading.grid(row=2, column=0, columnspan=2, sticky="e")
    
        self.lbl_speed = tk.Label(right_panel, text="Velocidade: -- cm/s", font=("Arial",11))
        self.lbl_speed.grid(row=3, column=0, columnspan=2, sticky="e")

        self.distancia_label = tk.Label(right_panel, text="Distância: -- m", font=("Arial",11))
        self.distancia_label.grid(row=4, column=0, sticky="e", pady=(6,0), padx=(0,8))

        self.ground_label = tk.Label(right_panel, text="Obstáculo: -- cm", font=("Arial",11))
        self.ground_label.grid(row=4, column=1, sticky="e", pady=(6,0))

        too_right_panel = tk.Frame(
            bottom,
            bd=1,
            relief="ridge",
            padx=5,
            pady=3,
            bg="black",
            width=RIGHT_PANEL_WIDTH,
            height=RIGHT_PANEL_HEIGHT
        )
        too_right_panel.grid(row=0, column=5, sticky="ne", padx=(5,0))
        too_right_panel.grid_propagate(False)

        # --- Widget IMU (Ax, Ay, Gz) ---
        self.imu_widget = IMUWidget(
            too_right_panel,
            width=RIGHT_PANEL_WIDTH,
            height=180,
            ui_scale=getattr(self, "ui_scale", 0.9)
        )
        self.imu_widget.grid(row=0, column=0, columnspan=2,
                             sticky="nsew", padx=4, pady=(8,4))

        # --- Widget XVF3800 DOA (abaixo do IMU) ---
        self.xvf_widget = XVFWidget(
            too_right_panel,
            width=RIGHT_PANEL_WIDTH,
            height=220,
            ui_scale=getattr(self, "ui_scale", 1.0),
            bg="black"
        )
        self.xvf_widget.grid(row=1, column=0, columnspan=2,
                             sticky="nsew", padx=4, pady=(4,8))

    # ---------------- menu ações ----------------
    def open_help(self):
        messagebox.showinfo(
            "Ajuda",
            "GUI Cliente PC:\n"
            "- Esquerda: mapa + LiDAR + trilha\n"
            "- Centro/Direita: câmeras vindas do Pi\n"
            "- Joystick 1: pan/tilt\n"
            "- Joystick 2: movimento\n"
            "- Configuração: edita Calibration.yaml remoto"
        )

    def open_add_user(self):
        # salva último frame recebido
        telem = self.link.get_telem()
        if not telem or not telem.get("cam_jpg"):
            messagebox.showwarning("Usuário", "Sem imagem recebida do Pi ainda.")
            return

        jpg = telem["cam_jpg"]
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            messagebox.showwarning("Usuário", "Falha ao decodificar imagem.")
            return

        filename = filedialog.asksaveasfilename(
            title="Salvar imagem do usuário",
            defaultextension=".jpg",
            filetypes=[("JPEG files","*.jpg")]
        )
        if filename:
            cv2.imwrite(filename, img)
            messagebox.showinfo("Usuário", f"Imagem salva em:\n{filename}")
    # ---------------- config remoto ----------------
    def _try_load_cfg_once(self):
        """Tenta puxar cfg remoto pra ajustar mapa/resolução no PC."""
        try:
            data = self.remote_yaml.load()
            slam2 = data.get("SLAM2", {}) or data.get("SLAM2", {})
            
            self.canvas_w_px = int(slam2.get("canvas_w_px", 0))            
            self.canvas_h_px = int(slam2.get("canvas_h_px", 0) )
            self.cam_w = self.canvas_w_px
            self.cam_h = self.canvas_h_px
            self.world_w_m = float(slam2.get("world_w_m", 0))
            self.world_h_m = float(slam2.get("world_h_m", 0))
            self.grid_res_m = float(slam2.get("grid_res_m", 0))
            self.tf = MapTF(self.canvas_w_px, self.canvas_h_px, self.world_w_m, self.world_h_m, self.grid_res_m,0,0,0)

            camera = data.get("camera", {}) or data.get("Camera", {})

        
            print("✅ cfg remoto carregado para parâmetros de mapa.")
        except Exception as e:
            print(f"[WARN] Não consegui ler cfg remoto: {e}")

    def open_config(self):
        try:
            data = self.remote_yaml.load()
        except Exception as e:
            messagebox.showerror("Configuração", f"Falha ao abrir YAML remoto:\n{e}")
            return

        win = tk.Toplevel(self.root)
        win.minsize(1024,800)
        win.title("Configuração (Calibration.yaml no Raspberry)")
        win.geometry("1024x800")

        self._cfg_data = data
        self._cfg_widgets = {}

        nb = ttk.Notebook(win)
        nb.pack(fill="both", expand=True, padx=8, pady=8)

        def make_scrollable(parent):
            outer = ttk.Frame(parent); outer.pack(fill="both", expand=True)
            canvas = tk.Canvas(outer, borderwidth=0)
            vsb = ttk.Scrollbar(outer, orient="vertical", command=canvas.yview)
            canvas.configure(yscrollcommand=vsb.set)
            vsb.pack(side="right", fill="y")
            canvas.pack(side="left", fill="both", expand=True)
            inner = ttk.Frame(canvas)
            canvas.create_window((0,0), window=inner, anchor="nw")


            inner.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
            return inner

        _re_int = re.compile(r'^[-+]?\d*$')
        _re_float = re.compile(r'^[-+]?((\d+(\.\d*)?)|(\.\d*))?([eE][-+]?\d*)?$')
        vcmd_int   = (self.root.register(lambda s, p=_re_int: bool(p.fullmatch(s))), "%P")
        vcmd_float = (self.root.register(lambda s, p=_re_float: bool(p.fullmatch(s))), "%P")

        def _mk_field(parent, key, value, keypath, row):
            ttk.Label(parent, text=str(key)).grid(row=row, column=0, sticky="w", padx=6, pady=4)

            if isinstance(value, bool):
                var = tk.BooleanVar(value=value)
                cb  = ttk.Checkbutton(parent, variable=var)
                cb.grid(row=row, column=1, sticky="w", padx=6, pady=4)
                self._cfg_widgets[tuple(keypath)] = var
                return

            if isinstance(value, int) and not isinstance(value, bool):
                var = tk.StringVar(value=str(value))
                ent = ttk.Entry(parent, textvariable=var, validate="key", validatecommand=vcmd_int, width=24)
                ent.grid(row=row, column=1, sticky="w", padx=6, pady=4)
                self._cfg_widgets[tuple(keypath)] = var
                return

            if isinstance(value, float):
                var = tk.StringVar(value=str(value))
                ent = ttk.Entry(parent, textvariable=var, validate="key", validatecommand=vcmd_float, width=24)
                ent.grid(row=row, column=1, sticky="w", padx=6, pady=4)
                self._cfg_widgets[tuple(keypath)] = var
                return

            if isinstance(value, (list, tuple)):
                var = tk.StringVar(value=", ".join(map(str, value)))
                ent = ttk.Entry(parent, textvariable=var, width=48)
                ent.grid(row=row, column=1, sticky="we", padx=6, pady=4)
                self._cfg_widgets[tuple(keypath)] = var
                return

            var = tk.StringVar(value="" if value is None else str(value))
            ent = ttk.Entry(parent, textvariable=var, width=48)
            ent.grid(row=row, column=1, sticky="we", padx=6, pady=4)
            self._cfg_widgets[tuple(keypath)] = var

        def _build_dict(parent, dct, keypath=(), start_row=0):
            row = start_row
            for k, v in dct.items():
                kp = keypath + (k,)
                if isinstance(v, dict):
                    lf = ttk.LabelFrame(parent, text=str(k))
                    lf.grid(row=row, column=0, columnspan=2, sticky="nsew", padx=6, pady=6)
                    _build_dict(lf, v, keypath=kp, start_row=0)
                    row += 1
                else:
                    _mk_field(parent, k, v, kp, row)
                    row += 1

        if data and all(isinstance(v, dict) for v in data.values()):
            for top_key, sub in data.items():
                tab = ttk.Frame(nb); nb.add(tab, text=str(top_key))
                inner = make_scrollable(tab)
                _build_dict(inner, sub, keypath=(top_key,))
        else:
            tab = ttk.Frame(nb); nb.add(tab, text="Geral")
            inner = make_scrollable(tab)
            _build_dict(inner, data)

        def _coerce(original, var):
            if isinstance(original, bool):
                return bool(var.get())
            if isinstance(original, int) and not isinstance(original, bool):
                s = var.get().strip(); return int(s) if s else 0
            if isinstance(original, float):
                s = var.get().strip(); return float(s) if s else 0.0
            if isinstance(original, (list, tuple)):
                s = var.get()
                parts = [p.strip() for p in s.split(",")] if s.strip() else []
                out=[]
                for p in parts:
                    if p== "": continue
                    try:
                        if "." in p or "e" in p.lower(): out.append(float(p))
                        else: out.append(int(p))
                    except: out.append(p)
                return out
            return var.get()

        def rebuild(dct, keypath=()):
            out={}
            for k,v in dct.items():
                kp = keypath + (k,)
                if isinstance(v, dict):
                    out[k] = rebuild(v, kp)
                else:
                    var = self._cfg_widgets.get(kp)
                    out[k] = _coerce(v,var) if var is not None else v
            return out

        def save_remote():
            if data and all(isinstance(v, dict) for v in data.values()):
                new_data = {k: rebuild(v, (k,)) for k, v in data.items()}
            else:
                new_data = rebuild(data)

            try:
                self.remote_yaml.save(new_data)
            except Exception as e:
                messagebox.showerror("Erro", f"Falha ao salvar no Raspberry:\n{e}")
                return

            # opcional: pedir reload no runtime do Pi (se handler existir)
            self.link.send_cmd("reload_config", {})
            self.write_status("✅ Calibration.yaml salvo no Raspberry (SFTP).")
            self._try_load_cfg_once()
            win.destroy()
            messagebox.showinfo("OK", "✅ YAML salvo no Raspberry.\n(Reinicie o server ou habilite reload)")

        btns = ttk.Frame(win); btns.pack(fill="x", padx=8, pady=8)
        ttk.Button(btns, text="Cancelar", command=win.destroy).pack(side="right", padx=4)
        ttk.Button(btns, text="Salvar no Raspberry", command=save_remote).pack(side="right", padx=4)
    # ---------------- desenho ----------------
    def _unit_from_theta_deg(self, deg: float):
        """theta: 0°=+X (direita), CCW+ -> unit no mundo (+Y pra cima)."""
        r = math.radians(deg % 360.0)
        return math.cos(r), math.sin(r)

    def _unit_from_theta_rad(self, th: float):
        return math.cos(th), math.sin(th)

    def _draw_robot(self):
        xpx, ypx = self.tf.meters_to_px(self.odo_x, self.odo_y)

        th = float(getattr(self, "odo_theta_rad", 0.0))
        # se vier em graus por engano, converte
        import math
        if abs(th) > 2*math.pi + 0.5:
            th = math.radians(th)

        dxw = math.cos(th)   # mundo: +X
        dyw = math.sin(th)   # mundo: +Y (esquerda)
        dxc, dyc = dxw, -dyw # canvas: y invertido

        L = 20
        arr = 6

        p1 = (xpx, ypx)
        p2 = (xpx + int(L*dxc), ypx + int(L*dyc))

        # perp no canvas
        px, py = -dyc, dxc
        base = (p2[0] - int(arr*dxc), p2[1] - int(arr*dyc))
        left  = (base[0] + int(arr*px), base[1] + int(arr*py))
        right = (base[0] - int(arr*px), base[1] - int(arr*py))

        r = 4
        if self._cv_robot_dot is None:
            self._cv_robot_dot = self.canvas_map.create_oval(xpx-r, ypx-r, xpx+r, ypx+r, fill="#ff6b6b", outline="")
        else:
            self.canvas_map.coords(self._cv_robot_dot, xpx-r, ypx-r, xpx+r, ypx+r)

        if self._cv_robot_ln is None:
            self._cv_robot_ln = self.canvas_map.create_line(p1[0], p1[1], p2[0], p2[1], fill="#3ec1d3", width=2)
        else:
            self.canvas_map.coords(self._cv_robot_ln, p1[0], p1[1], p2[0], p2[1])

        if self._cv_robot_id is None:
            self._cv_robot_id = self.canvas_map.create_polygon(p2[0], p2[1], left[0], left[1], right[0], right[1],
                                                            fill="#3ec1d3", outline="")
        else:
            self.canvas_map.coords(self._cv_robot_id, p2[0], p2[1], left[0], left[1], right[0], right[1])

    def _draw_path(self):
        flat=[]
        if self.path_pts_world and len(self.path_pts_world)>=2:
            for (wx,wy) in self.path_pts_world[-2000:]:
                cx,cy = self.tf.meters_to_px(wx,wy)
                flat.extend([cx,cy])

            if self._cv_path_id is None:
                self._cv_path_id = self.canvas_map.create_line(*flat, fill="#7eff7e", width=2, smooth=True, tags=("trail",))
            else:
                self.canvas_map.coords(self._cv_path_id, *flat)

        # planned
        if self._cv_target_id is not None:
            try: self.canvas_map.delete(self._cv_target_id)
            except Exception: pass
            self._cv_target_id=None

        if self.path_planned:
            path_canvas=[]
            for (r,c) in self.path_planned:
                cell = self.tf.cell_to_px
                x0=c*cell; y0=r*cell
                path_canvas.extend([x0,y0])
            if len(path_canvas)>=4:
                self._cv_target_id = self.canvas_map.create_line(*path_canvas, fill="#F8E808", width=2, dash=(6,3), smooth=True)

    def _draw_goal(self):
        cell = self.tf.cell_to_px
        # apaga anterior
        for attr in ("_cv_goal_id","_cv_goal_label_id"):
            it = getattr(self, attr, None)
            if it is not None:
                try: self.canvas_map.delete(it)
                except Exception: pass
                setattr(self, attr, None)

        if self.goal_cell:
            r,c = self.goal_cell
            x0=c*cell; y0=r*cell
            self._cv_goal_id = self.canvas_map.create_rectangle(
                x0,y0,x0+cell,y0+cell, outline="#ffd166", width=2
            )
            self._cv_goal_label_id = self.canvas_map.create_text(
                x0+cell+8, y0+cell/2, text="GOAL", anchor="w",
                fill="#ffd166", font=("Arial",11,"bold")
            )
  
    def _draw_lidar(self, lidar_pairs):
        """
        lidar_pairs: Nx2 [(ang_rel_deg, dist_m)]
        - RELATIVO AO ROBÔ/LIDAR: 0°=frente, CCW+
        pose:
        - self.odo_x, self.odo_y, self.odo_theta_rad (rad, 0=+X, CCW+)
        """
        if not lidar_pairs:
            if getattr(self, "_cv_lidar_id", None):
                self.canvas_map.itemconfigure(self._cv_lidar_id, state="hidden")
            return

        coords = []

        # pose do robô no mundo
        x0 = float(self.odo_x)
        y0 = float(self.odo_y)
        th = float(getattr(self, "odo_theta_rad", 0.0))  # GARANTA que isso é RAD
        for ang_deg, dist_m in lidar_pairs:
            try:
                d = float(dist_m)
                a = float(ang_deg)
            except Exception:
                continue
            if not np.isfinite(d) or d <= 0.0:
                continue

            # endpoint no mundo usando extrínsecos do lidar (offset + yaw)
            xw, yw = self.tf.ray_end_world((x0, y0, th), a, d)

            cx, cy = self.tf.meters_to_px(xw, yw)
            coords.extend([cx - 1, cy, cx + 1, cy])

        if len(coords) < 4:
            if getattr(self, "_cv_lidar_id", None):
                self.canvas_map.itemconfigure(self._cv_lidar_id, state="hidden")
            return

        if getattr(self, "_cv_lidar_id", None) is None:
            self._cv_lidar_id = self.canvas_map.create_line(
                *coords, fill="#55AADD", width=1, tags=("lidar",)
            )
        else:
            self.canvas_map.coords(self._cv_lidar_id, *coords)
            self.canvas_map.itemconfigure(self._cv_lidar_id, state="normal")

    def _draw_occ_overlay(self):
        # --- se não há grid, remove overlay e sai ---
        if self.occ_prob is None:
            if hasattr(self, "_cv_ogm_id") and self._cv_ogm_id is not None:
                try:
                    self.canvas_map.delete(self._cv_ogm_id)
                except Exception:
                    pass
                self._cv_ogm_id = None
            self._ogm_photo = None
            return

        occ = self.occ_prob
        H, W = occ.shape

        # --- cria imagem RGB ---
        img = np.zeros((H, W, 3), dtype=np.uint8)

        # desconhecido (-1) → preto (default)
        # livre (0) → cinza claro
        img[occ == 0] = (100, 100, 100)

        # ocupado (1) → vermelho
        img[occ == 1] = (200, 200, 200)

        # --- resize para canvas ---
        im = Image.fromarray(img, mode="RGB").resize(
            (self.canvas_w_px, self.canvas_h_px),
            resample=Image.NEAREST
        )

        # ⚠️ manter referência viva
        self._ogm_photo = ImageTk.PhotoImage(im)

        # --- cria OU atualiza ---
        if not hasattr(self, "_cv_ogm_id") or self._cv_ogm_id is None:
            self._cv_ogm_id = self.canvas_map.create_image(
                self.canvas_w_px // 2,
                self.canvas_h_px // 2,
                image=self._ogm_photo,
                anchor="center",
                tags=("ogm",)
            )
            # garante ficar no fundo
            self.canvas_map.tag_lower(self._cv_ogm_id)
        else:
            # apenas troca a imagem (NÃO acumula!)
            self.canvas_map.itemconfig(self._cv_ogm_id, image=self._ogm_photo)
    
    def _draw_dynamic_map_layer(self):
        # limpa camada anterior
        try:
            self.canvas_map.delete("dynamic_obj")
        except Exception:
            pass

        layer = getattr(self, "dynamic_map_layer", None)
        if not layer:
            return

        tf = getattr(self, "tf", None)
        if tf is None:
            return
        
        colors = {
            "camera_box": "#ff00ff",       # câmera = magenta
            "sonar_dynamic": "#ffff00",    # sonar = amarelo
            "lidar_dynamic": "#ff9900",    # lidar = laranja
            "fusion": "#00ff00",           # fusão = verde
        }

        for obj in layer:
            try:
                x = float(obj.get("x", 0.0))
                y = float(obj.get("y", 0.0))
                source = str(obj.get("source", ""))
                moving = bool(obj.get("moving", False))
                obj_id = obj.get("id", "?")
            except Exception:
                continue

            try:
                px, py = tf.meters_to_px(x, y)
                px = int(px)
                py = int(py)
            except Exception:
                continue

            if px < 0 or py < 0 or px >= self.canvas_w_px or py >= self.canvas_h_px:
                continue

            color = colors.get(source, "#ffffff")
            r = 5 if moving else 3

            self.canvas_map.create_oval(
                px - r,
                py - r,
                px + r,
                py + r,
                fill=color,
                outline="white",
                width=1,
                tags=("dynamic_obj",)
            )

            if moving:
                self.canvas_map.create_oval(
                    px - r - 6,
                    py - r - 6,
                    px + r + 6,
                    py + r + 6,
                    outline=color,
                    width=2,
                    tags=("dynamic_obj",)
                )

            # vetor de velocidade
            vx = float(obj.get("vx", 0.0))
            vy = float(obj.get("vy", 0.0))

            if abs(vx) > 0.01 or abs(vy) > 0.01:
                scale_s = 0.2
                try:
                    px2, py2 = tf.meters_to_px(
                        x + vx * scale_s,
                        y + vy * scale_s,
                    )
                    px2 = int(px2)
                    py2 = int(py2)

                    self.canvas_map.create_line(
                        px,
                        py,
                        px2,
                        py2,
                        fill=color,
                        width=2,
                        arrow="last",
                        tags=("dynamic_obj",)
                    )
                except Exception:
                    pass

            source_short = (
                source
                .replace("_dynamic", "")
                .replace("_box", "")
            )

            self.canvas_map.create_text(
                px + 12,
                py - 12,
                text=f"{source_short}:{obj_id}",
                fill=color,
                anchor="w",
                font=("Arial", 8, "bold"),
                tags=("dynamic_obj",)
            )

        try:
            self.canvas_map.tag_raise("dynamic_obj")
        except Exception:
            pass
    
    def _draw_sonar_ray(self, dist_cm):
        for attr in ("_cv_sonar_sector_id", "_cv_sonar_center_id", "_cv_obstacle_id"):
            it = getattr(self, attr, None)
            if it is not None:
                try: self.canvas_map.delete(it)
                except Exception: pass
                setattr(self, attr, None)

        if dist_cm is None:
            return

        FOV_HALF_DEG = 15.0
        STEP_DEG = 3.0
        d_m = max(0.0, float(dist_cm) / 100.0)

        head_deg = float(self.odo_theta_deg) % 360.0

        x0c, y0c = self.tf.meters_to_px(self.odo_x, self.odo_y)

        pts = [(x0c, y0c)]
        start_deg = head_deg - FOV_HALF_DEG
        end_deg   = head_deg + FOV_HALF_DEG

        ang = start_deg
        while ang <= end_deg + 1e-6:
            dxw, dyw = self._unit_from_theta_deg(ang)
            xw = self.odo_x + d_m * dxw
            yw = self.odo_y + d_m * dyw
            xc, yc = self.tf.meters_to_px(xw, yw)
            pts.append((xc, yc))
            ang += STEP_DEG

        pts.append((x0c, y0c))

        if dist_cm < 30:
            sector_fill = "#ff595e"; sector_outline = "#ff8a8e"
        elif dist_cm < 70:
            sector_fill = "#ffca3a"; sector_outline = "#ffe08a"
        else:
            sector_fill = "#8ac926"; sector_outline = "#b8f28e"

        flat = [v for p in pts for v in p]
        self._cv_sonar_sector_id = self.canvas_map.create_polygon(
            *flat, fill=sector_fill, stipple="gray25",
            outline=sector_outline, width=1
        )

        # linha central
        dxh, dyh = self._unit_from_theta_deg(head_deg)
        x1w = self.odo_x + d_m * dxh
        y1w = self.odo_y + d_m * dyh
        x1c, y1c = self.tf.meters_to_px(x1w, y1w)

        self._cv_sonar_center_id = self.canvas_map.create_line(
            x0c, y0c, x1c, y1c, fill="#ffd166", dash=(4, 2)
        )

        r = 4
        self._cv_obstacle_id = self.canvas_map.create_oval(
            x1c - r, y1c - r, x1c + r, y1c + r, fill=sector_fill, outline=""
        )

    # ---------------- eventos / comandos ----------------
    def write_status(self, msg):
        ts = time.strftime("%H:%M:%S")
        self.status_text.insert(tk.END, f"[{ts}] {msg}\n")
        self.status_text.see(tk.END)

    def joystick_pan_tilt(self, x, y):
        now = time.time()
        if now - self._last_joy_send < 0.05:
            return
        self._last_joy_send = now
        self.link.send_cmd("joy_pan_tilt", {"x": x, "y": y})

    def joystick_move(self, x, y):
        now = time.time()
        if now - self._last_joy_send < 0.05:
            return
        self._last_joy_send = now

        w_rps = x * PI_MULT("car.max_radratio_rps", default=1.0) * -1.0
        v_cmps = y * PI_MULT("car.max_speed_cmps", default=50.0) * -1.0
        self.link.send_cmd("joy_move", {"v_cmps": v_cmps, "w_rps": w_rps})
   
    def toggle_move(self):
        self.enable_move = not self.enable_move
        self.link.send_cmd("toggle_move", {"flag": self.enable_move })
        self.toggle_mov_btn.config(
            text="Stop Moving" if self.enable_move else "Start Moving"
        )
        self.move_status_var.set("Moving" if self.enable_move else "Parado")
    
    def toggle_explore(self):
        self.enable_explore = not self.enable_explore
        self.link.send_cmd("toggle_explore", {"flag": self.enable_explore})
        self.toggle_exp_btn.config(text="Stop Exploration" if self.enable_explore else "Start Exploration")
    
    def toggle_dock(self):
        self.enable_dockreturn = not self.enable_dockreturn
        self.link.send_cmd("toggle_dock", {"flag": self.enable_dockreturn})    

    def toggle_scan(self):
        self.enable_scan = not self.enable_scan
        self.link.send_cmd("toggle_scan", {"flag": self.enable_scan})
        self.Scan_btn.config(text="Parar Scan" if self.enable_scan else "Iniciar Scan")

    def toggle_voice(self, auto=False):
        """
        Liga/desliga o agente de voz (pc_voice_agent.py) no PC.
        """
        if not self.voice_enabled:
            # ligar
            self.voice_agent.start(pi_ip=self.raspberry_ip)

           
            self.voice_enabled = True
            if hasattr(self, "voice_btn"):
                self.voice_btn.config(text="Voz do Raspbot: ON")
            if not auto:
                self.write_status("🎙️ Voz do Raspbot LIGADA .")
        else:
            # desligar
            self.voice_agent.stop()
            self.voice_enabled = False
            if hasattr(self, "voice_btn"):
                self.voice_btn.config(text="Voz do Raspbot: OFF")
            if not auto:
                self.write_status("🔇 Voz do Raspbot DESLIGADA.")
        self.link.send_cmd("toggle_voice", {"flag": self.voice_enabled})

    def beep_onoff(self):
        self.enable_beep = not self.enable_beep
        self.link.send_cmd("enable_beep", {"flag": self.enable_beep})
        self.btn_beep.config(text="Beep: ON" if self.enable_beep else "Beep: OFF")

    def _toggle_led(self, opt):
        # envia a cor como string
        self.link.send_cmd("led", {"color": opt})

    def on_click_map(self, ev):
        gx, gy = self.tf.px_to_meters(ev.x, ev.y)
        self.link.send_cmd("set_goal", {"x_m": gx, "y_m": gy})
    def _path_set(self, dist_m: float, yaw_deg: float):
        try:
            self.path_dist_var.set(float(dist_m))
            self.path_yaw_var.set(float(yaw_deg))
        except Exception:
            pass

    def _launch_path(self):
        # lê do Spinbox (DoubleVar já ajuda)
        try:
            dist_m = float(self.path_dist_var.get())
            yaw_deg = float(self.path_yaw_var.get())
        except Exception:
            self.write_status("⚠️ Valores inválidos no caminho.")
            return

        if not (-50.0 <= dist_m <= 50.0):
            self.write_status("⚠️ Distância fora do limite (-50..50 m).")
            return
        if not (-3600.0 <= yaw_deg <= 3600.0):
            self.write_status("⚠️ Yaw fora do limite.")
            return

        self.link.send_cmd("path_launch", {"dist_m": dist_m, "yaw_deg": yaw_deg})
        self.write_status(f"✅ Path: {dist_m:.2f} m, {yaw_deg:.0f}°")
    # ---------------- update loop ----------------
    def update_from_telem(self):
        telem = self.link.get_telem()
        if telem:
            try:
                self.odo_x, self.odo_y, self.odo_theta_deg = telem.get("pose",[0,0,0])
                self.odo_theta_rad = np.deg2rad(self.odo_theta_deg)

                self.distance_value = telem.get("sonar_cm")
                self.ground_infrared = telem.get("ground_infrared")
                self.bump_state = telem.get("bump_state")

                self.path_pts_world = telem.get("path", []) or []
                self.path_planned = telem.get("path_planned")
                self.goal_cell = telem.get("goal_cell")
                self.enable_scan = telem.get("enable_scan")
                self.enable_scan = telem.get("enable_scan")
                self.enable_move = telem.get("enable_move")
                self.enable_explore = telem.get("enable_explore")
                self.enable_dockreturn = telem.get("enable_dockreturn")
                self.enable_mic = telem.get("enable_mic")
                self.enable_beep = telem.get("enable_beep")
                self.led_color_seted = telem.get("led_color_seted")
                self.dynamic_map_layer =  telem.get("dynamic_map_layer")

                self.atualizar_gui_com_telem(self.enable_scan,self.enable_move,self.enable_explore,self.enable_mic)

                self.atualizar_led_da_gui(self.led_color_seted) 
                # imagens
                cam_jpg = telem.get("cam_jpg")
                if cam_jpg:
                    img = cv2.imdecode(np.frombuffer(cam_jpg, np.uint8), cv2.IMREAD_COLOR)
                    if img is not None:
                        img = cv2.resize(img, (int(self.cam_w), int(self.cam_h)))
                        img_rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                        imgtk = ImageTk.PhotoImage(Image.fromarray(img_rgb))
                        self._photo_cam = imgtk
                        self.label_cam1.configure(image=imgtk)

               
                write_s = telem.get("write_status")
                if write_s and self.write_s != write_s:
                    self.write_status(write_s)
                    self.write_s=write_s

                self.batt_widget.set_battery(telem.get("perbat"), telem.get("bat_status"))
                # OGM
                if "occ_z" in telem and "occ_shape" in telem:
                    try:
                        occ_u8 = np.frombuffer(zlib.decompress(telem["occ_z"]), np.uint8)
                        H,W = telem["occ_shape"]
                        occ_u8 = occ_u8.reshape((H,W))
                        self.occ_prob = occ_u8.astype(np.float32)-1
                    except Exception:
                        pass
                lidar = telem.get("lidar", [])
                # desenhar mapa
                self._draw_lidar(lidar)
                self._draw_robot()
                self._draw_path()
                self._draw_goal()
                self._draw_occ_overlay()
                self._draw_dynamic_map_layer()
                # sonar vem em cm
                dist_cm = telem.get("sonar_cm", None)

                # desenha o raio
                self._draw_sonar_ray(dist_cm)

                # labels direita
                h = float(self.odo_theta_deg)%360.0
                self.lbl_heading.config(text=f"X {self.odo_x:1.2f} - Y {self.odo_y:1.2f}m - YAW: {h:6.1f}° - Ang Ratio: {float(telem.get('w_fdb',0)):1.2f} rad/s ")
                self.lbl_speed.config(text=f"Velocidade: {float(telem.get('speed_fdb',0)):+2.2f} cm/s -  {self.bump_state}")
                self.distancia_label.config(text=f"Distância: {float(telem.get('dist_total_m',0)):2.2f} m" )
                if self.distance_value:
                    self.ground_label.config(text=f"Obstáculo: {self.distance_value:3.2f} cm - Ground sensor {all(self.ground_infrared)}")
                else:
                    self.ground_label.config(text=f"Obstáculo: N/A cm - Ground sensor {all(self.ground_infrared)}")

                # bússola
                theta = math.radians(h)
                if self._needle is None:
                    (self._needle,) = self.ax.plot([theta,theta],[0.0,1.0], linewidth=3)
                else:
                    self._needle.set_xdata([theta,theta])
                    self._needle.set_ydata([0.0,1.0])
                self.canvas_heading.draw_idle()

                # ... já existe: pose, sonar, path, imagens, etc.

                imu_ax = telem.get("imu_ax", None)
                imu_ay = telem.get("imu_ay", None)
                imu_gz = telem.get("imu_gz_dps", None)
                
                if imu_ax is not None and imu_ay is not None and imu_gz is not None:
                    try:
                        self.imu_widget.set_values(float(imu_ax),
                                                   float(imu_ay),
                                                   float(imu_gz))
                    except Exception as e:
                        print("[IMUWidget err]", e)

                # --- XVF3800 DOA / energia / confiança (painel abaixo do IMU) ---
                xvf_dbg = telem.get("xvf_debug", None)
                if xvf_dbg:
                    try:
                        self.xvf_widget.set_data(xvf_dbg)
                    except Exception as e:
                        print("[XVFWidget err]", e)
                # Realimenta checklist de cores


            except Exception as e:
                print("[GUI update err]", e)

        self.root.after(30, self.update_from_telem)
    
    def atualizar_led_da_gui(self, cor_do_robot: str):
        ROBOT2GUI = {
            "vermelho":  "Vermelho",
            "verde":     "Verde",
            "azul":      "Azul",
            "branco":    "Branco",
            "amarelo":   "Amarelo",
            "roxo":      "Roxo",
            "ciano":     "Ciano",
            "laranja":   "Laranja",
            "rosa":      "Rosa",
            "arco_iris": "Arco Iris",
            "piscando":  "Piscando",
            "off":       "Off",
            "desligado": "Off",
        }
        def normaliza_cor(txt: str) -> str:
            if not txt:
                return "off"
            return txt.strip().lower().replace(" ", "_")
        key = normaliza_cor(cor_do_robot)

        texto_gui = ROBOT2GUI.get(key, "Off")

        # Isso atualiza o grupo de Radiobuttons automaticamente
        self.led_choice.set(texto_gui)

    def atualizar_gui_com_telem(self, enable_scan,enable_move,enable_explore,enable_mic ):
        """
        Atualiza TODOS os botões e variáveis do painel
        com o estado de telemetria vindo do Raspberry.
        """
        # 1) Atualiza variáveis internas        # 2) Atualiza textos dos botões + status
        # Movimento
        move = enable_move
        self.toggle_mov_btn.config(
            text="Stop Moving" if move else "Start Moving"
        )
        self.move_status_var.set("Moving" if move else "Parado")

        # Exploração
        exp = enable_explore
        self.toggle_exp_btn.config(
            text="Stop Exploration" if exp else "Start Exploration"
        )

        # Scan
        scan = enable_scan
        self.Scan_btn.config(
            text="Parar Scan" if scan else "Iniciar Scan"
        )

        # Voz (beep/agent ligado)
        mic = self.enable_mic
        self.voice_btn.config(
            text="Voz do Raspbot: ON" if mic else "Voz do Raspbot: OFF"
        )

    def on_close(self):
            # 1) pede pro Pi encerrar robot_server
            try:
                self.link.send_cmd("shutdown", {})
            except Exception as e:
                print("[WARN] não consegui mandar shutdown:", e)

            # 2) para agente de voz
            try:
                if hasattr(self, "voice_agent"):
                    self.voice_agent.stop()
            except Exception:
                pass

            # 3) fecha sockets/threads locais do PC
            try:
                self.link.close()
            except Exception:
                pass


# -------- helper simples para escala do joystick --------
def PI_MULT(key, default=1.0):
    # no PC a cfg pode não estar carregada, então usamos default
    return default

# ==========================
# main
# ==========================
def main():
    root = tk.Tk()

    d = RaspberryDiscovery()
    ip = None
    while ip is None:
        ip = d.find_raspberry()

    app = AppPC(root, ip)

    # caminhos dos scripts no Raspberry
    remote_server = "/home/pi/RaspBot_V1.1/robot_server.py"

    if ip:
        # sobe o robot_server no Pi
        threading.Thread(
            target=lambda: d.open_robot_server_on_pi(
                ip,
                remote_path=remote_server,
                edit=False,
                background=True
            ),
            daemon=True
        ).start()

        # pequena pausa só pra não atropelar o segundo comando
        time.sleep(0.5)


        print("✅ robot_server.py e mic_proxy.py disparados no Raspberry")
    else:
        print("❌ Não achei Raspberry na subrede.")


    def on_close():
        # 1) pede para o AppPC fechar bonito (shutdown pro Pi + parar voz + fechar link)
        try:
            app.on_close()
        except Exception as e:
            print("Erro ao fechar AppPC:", e)

        # 2) garante que os processos no Raspberry morreram (robot_server + mic_proxy)
        try:
            d.stop_remote_processes(ip)
        except Exception as e:
            print("Erro ao parar processos remotos no Pi:", e)

        # 3) por fim, destrói a janela
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
