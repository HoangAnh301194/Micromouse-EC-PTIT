"""Double Wall wire decoding and one-canvas analysis; raw wire units kept in CSV."""
import csv
import math
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
KEYS=("ms","lr","rr","lraw","rraw","l","r","e","p","i","d","u","ref_l","ref_r","sp_l","sp_r","pwm_l","pwm_r","dl","dr","wl","wr","age","imu","yaw","gz")
CAL_KEYS=("ms","scan","n","lraw","rraw","l","r","age")
META=("kp100","ki100","kd100","speed","cells","cap","speed_pps")
GROUPS={
 "IR ADC":("ADC",("lraw","l","lr","rraw","r","rr")),
 "Wall error":("normalized",("error_l","error_r","error","zero")),
 "Wall state":("mask (0 none / 1 left / 2 right / 3 both)",("wall_mode","wl","wr")),
 "PID response":("PPS",("P","I","D","output","cap_pos","cap_neg")),
 "Wheel speed":("PPS",("ref_l","sp_l","ref_r","sp_r")),
 "PWM":("permille",("pwm_l","pwm_r")),
 "MPU yaw":("deg",("yaw_deg",)),
 "Gyro Z":("deg/s",("gyro",)),
}
def decode(line,keys=KEYS):
    try:
        fields=dict(x.split("=",1) for x in line.strip().split(",")[1:])
        d={k:int(fields[k]) for k in keys}
        if not 0<=d["ms"]<2147483648 or any(not 0<=d[k]<=4095 for k in ("lraw","rraw","l","r")):return None
        if keys==KEYS and (not 0<d["lr"]<=4095 or not 0<d["rr"]<=4095 or any(d[k] not in (0,1) for k in ("wl","wr","imu"))):return None
        return d
    except (ValueError,KeyError):return None
def plot_row(d):
    r=dict(d,t=d["ms"]/1000,zero=0,error=d["e"]/10000,wall_mode=d["wl"]+2*d["wr"],
        error_l=(d["l"]-d["lr"])/(d["l"]+d["lr"]+32),
        error_r=(d["r"]-d["rr"])/(d["r"]+d["rr"]+32))
    for k,v in (("P","p"),("I","i"),("D","d"),("output","u")):r[k]=d[v]/100
    if d["imu"]:r.update(yaw_deg=d["yaw"]/100,gyro=d["gz"]/100)
    if "cap" in d and ("speed_pps" in d or "speed" in d):
        base=d["speed_pps"] if "speed_pps" in d else 850*d["speed"]/100
        cap=min(d["cap"],.45*base,1100-base)
        r.update(cap_pos=cap,cap_neg=-cap)
    if r["wall_mode"]==0 or ("speed_pps" not in d and "speed" in d and r["wall_mode"]!=3):r.pop("error",None)
    return r
def read_run(path):
    rows=[]
    with open(path,encoding="utf-8-sig",newline="") as f:
        for row in csv.DictReader(f):
            d=decode("DW_CSV,"+",".join(f"{k}={row.get(k,'')}" for k in KEYS))
            if d is None:continue
            for k in META:
                if row.get(k):d[k]=int(row[k])
            rows.append(plot_row(d))
    return rows
def metrics(rows):
    if not rows:return "No samples"
    errors=[r["error"] for r in rows if "error" in r]
    err=(f"Wall RMSE {math.sqrt(sum(e*e for e in errors)/len(errors)):.4f} | peak {max(map(abs,errors)):.4f}" if errors else "Wall error unavailable")
    return f"n={len(rows)} | {err} | single {sum(r.get('wall_mode') in (1,2) for r in rows)} | no wall {sum(r.get('wall_mode')==0 for r in rows)} | PWM saturation {100*sum(max(abs(r['pwm_l']),abs(r['pwm_r']))>=200 for r in rows)/len(rows):.1f}% (sampled)"
class DoubleWallPlot:
    def __init__(self,parent):
        self.frame=ttk.Frame(parent);self.rows=[];self.a=[];self.b=[]
        self.group=tk.StringVar(value="Wall error");self.note=tk.StringVar()
        bar=ttk.Frame(self.frame);bar.pack(fill="x")
        ttk.Combobox(bar,textvariable=self.group,values=tuple(GROUPS),state="readonly",width=20).pack(side="left")
        ttk.Button(bar,text="Open A",command=lambda:self.open("a")).pack(side="left")
        ttk.Button(bar,text="Open B",command=lambda:self.open("b")).pack(side="left")
        ttk.Button(bar,text="Live only",command=self.clear).pack(side="left")
        self.labels=ttk.Frame(self.frame);self.labels.pack(fill="x")
        self.canvas=tk.Canvas(self.frame,bg="#101923",height=300);self.canvas.pack(fill="both",expand=True)
        ttk.Label(self.frame,textvariable=self.note,wraplength=1000).pack(fill="x")
        self.checks={};self.last_group=None
        self.colors=("#58c9ff","#ffcf65","#71dfa1","#ff8181","#c5a1ff","#bbbbbb")
    def clear(self):self.a=[];self.b=[]
    def open(self,which):
        path=filedialog.askopenfilename(filetypes=[("Double Wall CSV","*.csv")])
        if not path:return
        try:
            rows=read_run(path)
            if not rows:raise ValueError("No valid Double Wall rows")
            setattr(self,which,rows)
        except (OSError,ValueError) as exc:messagebox.showerror("Double Wall",str(exc))
    def draw(self,rows):
        unit,keys=GROUPS[self.group.get()]
        if self.last_group!=self.group.get():
            for widget in self.labels.winfo_children():widget.destroy()
            self.checks={}
            for i,k in enumerate(keys):
                v=tk.BooleanVar(value=True);self.checks[k]=v
                ttk.Checkbutton(self.labels,text=k,variable=v).pack(side="left")
            self.last_group=self.group.get()
        runs=[("A",self.a or rows)]
        if self.b:runs.append(("B",self.b))
        self.note.set(" | ".join(name+": "+metrics(run)+(" | "+str({k:run[0].get(k) for k in META}) if run else "") for name,run in runs))
        c=self.canvas;c.delete("all");w,h=c.winfo_width(),c.winfo_height()
        if w<100 or h<80:return
        keys=[k for k in keys if self.checks[k].get()]
        vals=[r[k] for _,run in runs for r in run for k in keys if k in r]
        if not vals:c.create_text(w/2,h/2,text="Waiting for data",fill="#abc0d0");return
        lo,hi=min(vals),max(vals)
        if hi-lo<1e-6:lo-=.5;hi+=.5
        span=max(.001,max(r["t"] for _,run in runs for r in run))
        x=lambda t:55+(w-70)*t/span
        y=lambda v:h-30-(h-55)*(v-lo)/(hi-lo)
        for i in range(5):
            v=lo+(hi-lo)*i/4;c.create_line(55,y(v),w-15,y(v),fill="#405063");c.create_text(50,y(v),anchor="e",text=f"{v:.3g}",fill="#abc0d0")
        for i in range(5):
            t=span*i/4;c.create_text(x(t),h-12,text=f"{t:.1f}s",fill="#abc0d0")
        c.create_text(8,8,anchor="nw",text=unit+" | A solid / B dashed",fill="#abc0d0")
        for j,(_,run) in enumerate(runs):
            for k in keys:
                color=self.colors[GROUPS[self.group.get()][1].index(k)%len(self.colors)]
                pts=[]
                for r in run:
                    if k in r:pts.extend((x(r["t"]),y(r[k])))
                    else:
                        if len(pts)>=4:c.create_line(*pts,fill=color,dash=(5,3) if j else (),width=2)
                        pts=[]
                if len(pts)>=4:c.create_line(*pts,fill=color,dash=(5,3) if j else (),width=2)
