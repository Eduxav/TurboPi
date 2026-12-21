import tkinter as tk
import math

class Joystick(tk.Frame):
    def __init__(self, master=None, size=150, radius=50, knob_size=15, callback=None, **kwargs):
        super().__init__(master, **kwargs)

        self.size = size
        self.center = size // 2
        self.radius = radius
        self.knob_size = knob_size
        self.callback = callback  # função a ser chamada sempre que o joystick mudar

        # Posição normalizada (-1 a 1)
        self.x, self.y = 0, 0

        # Canvas
        self.canvas = tk.Canvas(self, width=self.size, height=self.size, bg="lightgray")
        self.canvas.pack()

        # Área circular
        self.canvas.create_oval(self.center - self.radius, self.center - self.radius,
                                self.center + self.radius, self.center + self.radius,
                                outline="black")

        # Knob (botão)
        self.knob = self.canvas.create_oval(self.center - self.knob_size, self.center - self.knob_size,
                                            self.center + self.knob_size, self.center + self.knob_size,
                                            fill="blue")

        # Bind de eventos
        self.canvas.bind("<B1-Motion>", self._on_motion)
        self.canvas.bind("<ButtonRelease-1>", self._on_release)

    def _on_motion(self, event):
        dx = event.x - self.center
        dy = event.y - self.center
        dist = math.sqrt(dx**2 + dy**2)

        # Limita dentro do círculo
        if dist > self.radius:
            dx = dx * self.radius / dist
            dy = dy * self.radius / dist

        # Move knob
        self.canvas.coords(self.knob,
                           self.center + dx - self.knob_size,
                           self.center + dy - self.knob_size,
                           self.center + dx + self.knob_size,
                           self.center + dy + self.knob_size)

        # Normaliza
        self.x = dx / self.radius
        self.y = dy / self.radius

        if self.callback:
            self.callback(self.x, self.y)

    def _on_release(self, event):
        # Volta pro centro
        self.canvas.coords(self.knob,
                           self.center - self.knob_size,
                           self.center - self.knob_size,
                           self.center + self.knob_size,
                           self.center + self.knob_size)
        self.x, self.y = 0, 0

        if self.callback:
            self.callback(self.x, self.y)

