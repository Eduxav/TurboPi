#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import asyncio, platform, socket, subprocess, re, os, sys, tempfile, shlex,ipaddress
from contextlib import closing, suppress
from typing import Optional, List, Tuple
import posixpath

try:
    import paramiko
except ImportError:
    paramiko = None

def is_windows() -> bool:
    return platform.system().lower().startswith("win")
import tkinter as tk
from tkinter import ttk
import shutil

class PasswordDialog(tk.Toplevel):
    def __init__(self, parent, user, host, saved_password: str | None = None):
        super().__init__(parent)
        self.title("Conectar ao robô")
        self.resizable(False, False)
        self.transient(parent)
        self.grab_set()  # modal

        self.result_password = None
        self.result_remember = False

        # posiciona perto do parent
        try:
            self.geometry("+%d+%d" % (parent.winfo_rootx() + 80,
                                      parent.winfo_rooty() + 80))
        except Exception:
            pass

        frm = ttk.Frame(self, padding=10)
        frm.grid(row=0, column=0, sticky="nsew")

        lbl_txt = f"Senha para {user}@{host}:"
        ttk.Label(frm, text=lbl_txt).grid(row=0, column=0, columnspan=2, sticky="w")

        self.var_pwd = tk.StringVar(value=saved_password or "")
        self.entry_pwd = ttk.Entry(frm, textvariable=self.var_pwd, show="*", width=28)
        self.entry_pwd.grid(row=1, column=0, columnspan=2, pady=(5, 5), sticky="ew")

        self.var_show = tk.BooleanVar(value=False)
        chk_show = ttk.Checkbutton(
            frm, text="Mostrar", variable=self.var_show,
            command=self._toggle_show
        )
        chk_show.grid(row=2, column=0, sticky="w", pady=(0, 2))

        self.var_remember = tk.BooleanVar(value=bool(saved_password))
        chk_remember = ttk.Checkbutton(
            frm, text="Salvar senha", variable=self.var_remember
        )
        chk_remember.grid(row=2, column=1, sticky="e", pady=(0, 2))

        btn_ok = ttk.Button(frm, text="OK", command=self._on_ok)
        btn_cancel = ttk.Button(frm, text="Cancelar", command=self._on_cancel)
        btn_ok.grid(row=3, column=0, pady=(10, 0), sticky="e")
        btn_cancel.grid(row=3, column=1, pady=(10, 0), sticky="w")

        self.bind("<Return>", lambda e: self._on_ok())
        self.bind("<Escape>", lambda e: self._on_cancel())

        self.entry_pwd.focus_set()

    def _toggle_show(self):
        self.entry_pwd.config(show="" if self.var_show.get() else "*")

    def _on_ok(self):
        pwd = self.var_pwd.get()
        if not pwd:
            return
        self.result_password = pwd
        self.result_remember = self.var_remember.get()
        self.destroy()

    def _on_cancel(self):
        self.result_password = None
        self.result_remember = False
        self.destroy()

def ask_ssh_password(user: str, host: str, saved_password: str | None = None):
    """
    Abre um popup modal pedindo a senha de SSH.
    Retorna (password ou None se cancelou, remember_bool).
    """
    root = tk._get_default_root()
    if root is None:
        # fallback tosco se não tiver root (ideal é sempre ter)
        pwd = tk.simpledialog.askstring(
            "Senha SSH",
            f"Senha para {user}@{host}:",
            show="*"
        )
        return pwd, False

    dlg = PasswordDialog(root, user, host, saved_password)
    root.wait_window(dlg)
    return dlg.result_password, dlg.result_remember

class RaspberryDiscovery:
    """
    Encontra Raspberry Pi na mesma rede do PC (scan /24),
    tentando SSH com as credenciais configuradas.
    Depois permite abrir/baixar robot_server.py do Pi.
    """

    def __init__(self,
                 username: str = "pi",
                 password: str | None = None,
                 ssh_port: int = 22,
                 ping_timeout_ms: int = 300,
                 max_concurrency: int = 128):
        self.username = username
        self.password = password if password is not None else os.getenv("RASPBOT_SSH_PASSWORD")
        self.ssh_port = ssh_port
        self.ping_timeout_ms = ping_timeout_ms
        self.max_concurrency = max_concurrency

        self.found_ip: Optional[str] = None
        self.last_error: Optional[str] = None
        self._ssh_passwords = {}  # ip -> senha (apenas em memória)


    # ------------------------
    # Utilidades de rede
    # ------------------------
    @staticmethod
    def is_windows() -> bool:
        return platform.system().lower().startswith("win")

    @staticmethod
    def get_local_ip() -> str:
        """
        Pega o IP local do PC na rede atual (ex.: 192.168.0.34).
        """
        # 1) pega o IP da rota padrão (não precisa “funcionar”, é só pra escolher a interface)
        ip = None
        for target in ("8.8.8.8", "1.1.1.1"):
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                    s.connect((target, 80))
                    ip = s.getsockname()[0]
                if ip.startswith("192"):
                    # (opcional) garante que 172.* é privado (172.16-31)
                    if ip.startswith("192.") and not ipaddress.ip_address(ip).is_private:
                        pass
                    else:
                        return ip
            except OSError:
                pass
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                    s.connect((target, 80))
                    ip = s.getsockname()[0]
                if ip.startswith("172"):
                    # (opcional) garante que 172.* é privado (172.16-31)
                    if ip.startswith("172.") and not ipaddress.ip_address(ip).is_private:
                        pass
                    else:
                        return "172.20.176.1"            
            except OSError:
                pass
        return ip
    @staticmethod
    def get_prefix_from_ip(ip: str) -> str:
        """
        Assume /24 => prefixo x.y.z
        """
        parts = ip.split(".")
        return ".".join(parts[:3]),parts[-1]

    async def ping(self, ip: str) -> bool:
        """
        Ping cross-platform (rápido).
        """
        timeout_ms = self.ping_timeout_ms
        if self.is_windows():
            cmd = ["ping", "-n", "1", "-w", str(timeout_ms), ip]
        else:
            cmd = ["ping", "-c", "1", ip] if platform.system() == "Darwin" \
                  else ["ping", "-c", "1", "-W", str(max(1, timeout_ms // 1000)), ip]
        try:
            proc = await asyncio.create_subprocess_exec(
                *cmd, stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL
            )
            await asyncio.wait_for(proc.communicate(), timeout=timeout_ms/1000 + 0.5)
            return proc.returncode == 0
        except asyncio.TimeoutError:
            with suppress(ProcessLookupError):
                proc.kill()
            return False
        except Exception:
            return False

    @staticmethod
    def tcp_port_open(ip: str, port: int, timeout: float = 0.4) -> bool:
        with closing(socket.socket(socket.AF_INET, socket.SOCK_STREAM)) as s:
            s.settimeout(timeout)
            return s.connect_ex((ip, port)) == 0

    @staticmethod
    def resolve_name(ip: str) -> Optional[str]:
        try:
            return socket.gethostbyaddr(ip)[0]
        except Exception:
            return None


    # ------------------------
    # SSH helpers
    # ------------------------
    def _require_paramiko(self):
        if paramiko is None:
            raise RuntimeError("Paramiko não instalado. Rode: pip install paramiko")

    def _ssh_exec(self, ip: str, command: str, timeout: float = 3.0) -> Tuple[int, str, str]:
        """
        Executa comando SSH simples e retorna (exit_code, stdout, stderr).
        """
        self._require_paramiko()

        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        try:
            client.connect(
                ip,
                port=self.ssh_port,
                username=self.username,
                password=self.password,
                timeout=timeout,
                banner_timeout=timeout,
                auth_timeout=timeout,
            )
            stdin, stdout, stderr = client.exec_command(command, timeout=timeout)
            out = stdout.read().decode("utf-8", errors="ignore")
            err = stderr.read().decode("utf-8", errors="ignore")
            exit_code = stdout.channel.recv_exit_status()
            return exit_code, out, err
        finally:
            try:
                client.close()
            except Exception:
                pass

    def _is_raspberry(self, ip: str) -> bool:
        """
        Verifica se o host é Raspberry via SSH.
        """
        try:
            code, out, _ = self._ssh_exec(ip, "cat /etc/os-release && cat /etc/hostname")
            txt = out.lower()
            if "raspbian" in txt or "raspberry" in txt or "debian gnu/linux" in txt:
                return True
            return False
        except Exception:
            return False


    # ------------------------
    # Descoberta do Pi
    # ------------------------
    async def _sweep_candidates(self, hosts: List[str]) -> List[str]:
        sem = asyncio.Semaphore(self.max_concurrency)
        alive_with_ssh = []

        async def task(ip):
            async with sem:
                if await self.ping(ip):
                    if self.tcp_port_open(ip, self.ssh_port, 1.0):
                        alive_with_ssh.append(ip)

        await asyncio.gather(*(task(ip) for ip in hosts))
        return alive_with_ssh

    def find_raspberry(self, prefix: Optional[str] = None) -> Optional[str]:
        """
        Procura o Pi na mesma subrede.
        Retorna o IP encontrado (primeiro Pi confirmado).
        """
        startip = 15
        rangeip = 50
        if prefix is None:
            local_ip = self.get_local_ip()
            prefix,startip = self.get_prefix_from_ip(local_ip)
            startip= max(int(startip)-rangeip, 3)  # começa do 5 para evitar o .1 (gateway)
        #prefix = "172.28.117" ; startip=2
        #prefix = "172.20.176" ; startip=2
        #prefix = "192.168.15" ; startip=5
        #prefix = "10.0.0" ; startip=5

        hosts = [f"{prefix}.{i}" for i in range(startip,  min(int(startip)+2*rangeip, 255))]

        try:
            candidates = asyncio.run(self._sweep_candidates(hosts))
        except RuntimeError:
            # fallback p/ ambiente com loop já rodando
            loop = asyncio.new_event_loop()
            candidates = loop.run_until_complete(self._sweep_candidates(hosts))
            loop.close()

        # Tenta confirmar via SSH com as credenciais configuradas
        for ip in candidates:
            if self._is_raspberry(ip):
                self.found_ip = ip
                return ip

        self.found_ip = None
        return None


    # ------------------------
    # Abertura/Download do robot_server.py
    # ------------------------
    def get_robot_server_text(self, remote_path: str) -> str:
        """
        Lê o arquivo robot_server.py do Pi e devolve como string.
        """
        self._require_paramiko()
        if not self.found_ip:
            raise RuntimeError("Nenhum Pi encontrado. Rode find_raspberry() primeiro.")

        ip = self.found_ip
        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        client.connect(ip, port=self.ssh_port, username=self.username, password=self.password, timeout=5)

        try:
            sftp = client.open_sftp()
            with sftp.open(remote_path, "r") as f:
                return f.read().decode("utf-8", errors="ignore")
        finally:
            try: client.close()
            except Exception: pass

    def download_robot_server(self, remote_path: str, local_path: Optional[str] = None) -> str:
        """
        Baixa o robot_server.py do Pi para o PC.
        Retorna o caminho local salvo.
        """
        self._require_paramiko()
        if not self.found_ip:
            raise RuntimeError("Nenhum Pi encontrado. Rode find_raspberry() primeiro.")

        if local_path is None:
            base = os.path.basename(remote_path)
            local_path = os.path.join(tempfile.gettempdir(), base)

        ip = self.found_ip
        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        client.connect(ip, port=self.ssh_port, username=self.username, password=self.password, timeout=5)

        try:
            sftp = client.open_sftp()
            sftp.get(remote_path, local_path)
            return local_path
        finally:
            try: client.close()
            except Exception: pass

    def open_robot_server_in_pc(self, remote_path: str):
        """
        Baixa e abre o robot_server.py no editor padrão do Windows.
        """
        local = self.download_robot_server(remote_path)
        if self.is_windows():
            os.startfile(local)  # abre com editor padrão
        else:
            print(f"Arquivo salvo em: {local} (abra no seu editor)")
        return local
            
    def _run_remote_background(self, ip: str, remote_path: str):
        """
        Executa 'python3 <script>' em background no Raspberry via SSH+nohup.

        remote_path: caminho POSIX no Pi, ex:
            /home/pi/FaceDetect/robot_server.py
        """
        # separa diretório e script
        workdir = posixpath.dirname(remote_path)
        script  = posixpath.basename(remote_path)

        # log bonitinho: /home/pi/robot_server.log, /home/pi/mic_proxy.log
        log_name = os.path.splitext(script)[0] + ".log"

        cmd = (
            f"cd {workdir} && "
            # tenta ativar venv, se existir, mas não quebra se não tiver
            f"source .venv/bin/activate >/dev/null 2>&1 || true; "
            # roda em background com nohup
            f"nohup python3 {script} "
            f">/home/pi/{log_name} 2>&1 &"
        )

        ssh = paramiko.SSHClient()
        ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        ssh.connect(ip, username=self.username, password=self.password, timeout=10)
        ssh.exec_command(cmd)
        ssh.close()

    def stop_remote_processes(self, ip: str):
        """
        Mata robot_server.py e mic_proxy.py no Raspberry via SSH.
        Chamado ao fechar o GUI no PC.
        """
        if paramiko is None:
            print("Paramiko não disponível, não consigo parar processos remotos.")
            return

        try:
            ssh = paramiko.SSHClient()
            ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            ssh.connect(ip, username=self.username, password=self.password, timeout=10)

            # mata os dois processos; '|| true' evita erro se já tiverem morrido
            cmd = "pkill -f robot_server.py || true; pkill -f mic_proxy.py || true"
            ssh.exec_command(cmd)
            ssh.close()
            print(f"🛑 robot_server.py e mic_proxy.py parados no Raspberry {ip}")
        except Exception as e:
            print(f"[stop_remote_processes ERR] {e}")

    def open_robot_server_on_pi(self, ip: str, remote_path: str,
                                edit: bool = False,
                                background: bool = False):
        """
        Compatível com o uso antigo no GUI/pc_voice_agent.

        Ignora 'edit' e 'background' e SEMPRE roda o script
        em background no Pi usando paramiko (sem pedir senha).
        """
        try:
            self._run_remote_background(ip, remote_path)
            print(f"✅ {posixpath.basename(remote_path)} iniciado em background no Raspberry {ip}")
        except Exception as e:
            print(f"[open_robot_server_on_pi ERR] {e}")

    def ssh_open_robot_server_hint(self, ip: str, remote_path: str, edit: bool=False):
        if edit:
            return (
                f"ssh -t -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null "
                f"{self.username}@{ip} 'nano {remote_path}'"
            )
        else:
            remote_dir  = os.path.dirname(remote_path).replace("\\", "/")
            remote_file = os.path.basename(remote_path)
            run_cmd = (
                f"cd {remote_dir} && "
                f"if [ -f .venv/bin/activate ]; then source .venv/bin/activate; fi; "
                f"python3 {remote_file}"
            )
            return (
                f"ssh -t -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null "
                f"{self.username}@{ip} 'bash -lc \"{run_cmd}\"'"
            )
# ------------------------
# Exemplo de uso rápido
# ------------------------
if __name__ == "__main__":
    d = RaspberryDiscovery()
    ip = d.find_raspberry()

    if ip:
        print("✅ Raspberry encontrado em:", ip)

        # ajuste pro caminho real do teu projeto no Pi
        remote = "/home/pi/RaspBot_V1.1/robot_server.py"

        # abre automático no Pi (agora passa ip + path)
        d.open_robot_server_on_pi(ip, remote_path=remote)

        # imprime comando SSH (compatível com hint velho/novo)
        try:
            print(d.ssh_open_robot_server_hint(ip, remote))
        except TypeError:
            print(d.ssh_open_robot_server_hint(remote))

    else:
        print("❌ Não achei Raspberry na subrede.")
        