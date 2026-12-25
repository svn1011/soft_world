"""Independent Tk window for the simulator's bounded chamber commands."""
import os
import struct
import subprocess
from collections import deque
from pathlib import Path

SAMPLE = struct.Struct("<Id12f")
SPAN = 10
COLORS = ("#6150b8", "#007b78", "#bf4920")


class PressureWindow:
    def __init__(self):
        # Use Ubuntu's Tk and avoid Isaac's Python and shared-library search paths.
        env = {k:v for k,v in os.environ.items() if k not in
               ("PYTHONHOME", "PYTHONPATH", "LD_LIBRARY_PATH", "LD_PRELOAD", "TCL_LIBRARY", "TK_LIBRARY")}
        self.child = subprocess.Popen(["/usr/bin/python3", "-I", str(Path(__file__).resolve())],
                                      stdin=subprocess.PIPE, bufsize=0, env=env)
        os.set_blocking(self.child.stdin.fileno(), False)

    def send(self, trial, t, pa):
        if self.child.stdin.closed:
            return
        try:
            # A packet fits within PIPE_BUF. A busy viewer can skip a sample.
            os.write(self.child.stdin.fileno(), SAMPLE.pack(trial, t, *pa.flat))
        except BlockingIOError:
            pass
        except BrokenPipeError:
            self.child.stdin.close()

    def close(self):
        self.child.stdin.close()
        try:
            self.child.wait(timeout=1)
        except subprocess.TimeoutExpired:
            self.child.kill()
            self.child.wait()


def main():
    import tkinter as tk
    root = tk.Tk()
    root.title("Quadruped | Live pressure commands")
    root.geometry("960x630")
    root.minsize(740, 480)
    canvas = tk.Canvas(root, bg="white", highlightthickness=0)
    canvas.pack(fill="both", expand=True)
    history = deque(maxlen=601)
    pending = bytearray()
    os.set_blocking(0, False)

    def draw(event=None):
        canvas.delete("all")
        w,h = canvas.winfo_width(),canvas.winfo_height()
        def label(x,y,value,color="#203549",anchor="center",size=10):
            canvas.create_text(x,y,text=value,fill=color,anchor=anchor,font=("DejaVu Sans",size))
        label(18,23,"Chamber commands (kPa)",anchor="w",size=14)
        if not history:
            label(w/2,h/2,"Waiting for simulation data")
            return
        trial,t,*values = history[-1]
        label(w-18,23,f"Trial {trial}    •    {t:.2f} s",anchor="e")
        start = max(0,t-SPAN)
        for i,name in enumerate(("Front left","Front right","Rear left","Rear right")):
            x = i%2*w/2+48
            y = 83+i//2*(h-65)/2
            width,height = w/2-72,(h-65)/2-78
            label(x-36,y-22,name,anchor="w",size=11)
            for k in range(6):
                xx = x+k*width/5
                canvas.create_line(xx,y,xx,y+height,fill="#e2e9ef")
                label(xx,y+height+15,f"{start+2*k:.1f}",size=9)
            for v in (0,100,200,300,350):
                yy = y+height*(355-v)/360
                canvas.create_line(x,yy,x+width,yy,fill="#d8e1e8")
                label(x-7,yy,str(v),anchor="e",size=9)
            for j,color in enumerate(COLORS):
                idx = i*3+j
                label(x+width-(2-j)*width*.26,y-22,f"P{j+1} {values[idx]/1000:.1f}",color,"e",9)
                points = [(x+(row[1]-start)*width/SPAN,y+height*(355-row[2+idx]/1000)/360)
                          for row in history if row[1]>=start]
                if len(points)>1:
                    canvas.create_line(*points,fill=color,width=2,dash=(6,4) if j==2 else ())
        label(w/2,h-14,"Simulation time (s)")

    def refresh():
        changed = False
        while True:
            try:
                chunk = os.read(0,65536)
            except BlockingIOError:
                break
            if not chunk:
                root.destroy()
                return
            pending.extend(chunk)
            while len(pending)>=SAMPLE.size:
                row = SAMPLE.unpack_from(pending)
                del pending[:SAMPLE.size]
                if history and history[-1][0]!=row[0]:
                    history.clear()
                history.append(row)
                changed = True
        if changed:
            draw()
        root.after(80,refresh)

    canvas.bind("<Configure>",draw)
    root.after(80,refresh)
    root.mainloop()


if __name__ == "__main__":
    main()
