"""Motion analysis: aligned sampled telemetry, estimated relative pose (not ground truth)."""
import math
import csv
from pathlib import Path
import tkinter as tk
from tkinter import ttk
from double_wall_analysis import DoubleWallPlot

def save_odometry(path, rows):
    path=Path(path).with_suffix(".odom.csv")
    cols=("t","x_mm","y_mm","angle","drift_mm","odom_gap")
    with path.open("w",encoding="utf-8",newline="") as f:
        w=csv.DictWriter(f,fieldnames=cols,extrasaction="ignore")
        w.writeheader()
        w.writerows(r for r in rows if "x_mm" in r)

def metrics(rows):
    out=[]
    for side in ("L","R"):
        active=[r for r in rows if r.get("ref_"+side,0)!=0 and "speed_"+side in r]
        if active:
            rmse=math.sqrt(sum((r["ref_"+side]-r["speed_"+side])**2 for r in active)/len(active))
            sat=100*sum(abs(r.get("pwm_"+side,0))>=200 for r in active)/len(active)
            out.append(f"{side}: RMSE {rmse:.1f} PPS | saturation {sat:.1f}%")
    sync=[abs(r["sync"]) for r in rows if "sync" in r]
    if sync: out.append(f"Sync max {max(sync):.0f} counts")
    pose=[r for r in rows if "drift_mm" in r]
    if pose:
        r=pose[-1]
        out.append(f"Estimated drift {r['drift_mm']:.2f} mm" + (" (sample gap)" if r.get("odom_gap") else ""))
    if rows and "angle" in rows[-1] and "target" in rows[-1]:
        out.append(f"Angle error {rows[-1]['target']-rows[-1]['angle']:+.2f} deg")
    return " | ".join(out) or "Awaiting motion telemetry"

# Explicit mode policy, independent of stale rows. Each group shares units.
PLOTS={
 "angle":("Angular response — deg",("target","angle","angle_error","drift"),("target","angle")),
 "pd":("MPU PD — PPS",("pd_p","pd_d","pd_raw","pd_out","wheel_diff_ref"),("pd_raw","pd_out")),
 "wheel":("Wheel tracking error — PPS",("error_L","error_R","error_diff"),("error_L","error_R")),
 "enc":("Encoder response — counts",("count_L","count_R","norm_L","norm_R","sync"),("sync",)),
 "distance":("Distance response — mm",("distance_target","distance_actual","distance_error"),("distance_target","distance_actual")),
 "gyro":("Gyro Z — deg/s",("gyro",),("gyro",)),
 "arc_gyro":("Turn Arc gyro and encoder yaw rate — deg/s",
             ("gyro","gyro_enc","gyro_resid_peak","gyro_step_peak"),
             ("gyro","gyro_enc","gyro_resid_peak","gyro_step_peak")),
 "arc_front":("Front IR interval peaks — ADC",("front_peak_l","front_peak_r"),("front_peak_l","front_peak_r")),
 "pwm":("Motor PWM — permille",("pwm_L","pwm_R"),("pwm_L","pwm_R")),
 "age":("MPU data age — us",("age","age_limit"),("age","age_limit")),
 "xy":("Estimated XY — mm",(),()),
}
MODE_GROUPS={
 "1 Box Forward":("wheel","enc","distance"),
 "1 Box Forward + MPU":("angle","pd","wheel","enc","xy"),
 "MPU Heading Hold":("angle","pd","gyro","xy"),
 "MPU Test":("angle","gyro","age"),
 "Encoder Test":("enc",),
}
def groups_for(mode,advanced=False):
    if (mode or "").startswith("Motion Turn ") and mode != "Motion Turn DIAG":
        base = ("angle", "arc_gyro", "arc_front", "distance", "wheel", "xy")
    else:
        base=("angle","pd","enc","gyro","xy") if (mode or "").startswith("Pivot ") else MODE_GROUPS.get(mode,())
    if not advanced or not base: return base
    return base+tuple(k for k in ("pwm","age") if k not in base and
        ((k=="pwm" and mode!="MPU Test") or (k=="age" and mode not in ("Encoder Test","1 Box Forward"))))

class MotionAnalysisView:
    def __init__(self,parent,data):
        self.data=data; self.frozen=None; self.mode=None
        self.dw_plot=DoubleWallPlot(parent)
        bar=ttk.Frame(parent); bar.pack(fill="x")
        self.pause=ttk.Button(bar,text="Pause view",command=self.toggle);self.pause.pack(side="left")
        self.window=tk.StringVar(value="All")
        ttk.Label(bar,text="Time window:").pack(side="left",padx=5)
        ttk.Combobox(bar,textvariable=self.window,values=("All","Last 1 s","Last 2 s","Last 5 s"),width=12,state="readonly").pack(side="left")
        self.advanced=tk.BooleanVar(value=False)
        ttk.Checkbutton(bar,text="Advanced plots",variable=self.advanced).pack(side="right")
        self.note=tk.StringVar(value="Select a motion test")
        ttk.Label(parent,textvariable=self.note,wraplength=1050).pack(fill="x",pady=4)
        self.cursor=tk.StringVar(value="Move pointer over plot to inspect time")
        ttk.Label(parent,textvariable=self.cursor).pack(fill="x")
        self.grid=grid=ttk.Frame(parent);grid.pack(fill="both",expand=True)
        self.expanded=None; self.frames={}; self.layout_key=None; self.checks={}; self.check_buttons={}
        self.colors=("#ffcf65","#58c9ff","#ff8181","#71dfa1","#c5a1ff")
        style=ttk.Style(parent)
        for j,color in enumerate(self.colors): style.configure(f"Motion{j}.TCheckbutton",foreground=color)
        for i in range(2): grid.columnconfigure(i,weight=1,uniform="plot")
        self.canvases={}
        for key,(title,signals,defaults) in PLOTS.items():
            f=ttk.LabelFrame(grid,text=title);self.frames[key]=f
            bar=ttk.Frame(f);bar.pack(fill="x")
            ttk.Button(bar,text="Max / Restore",command=lambda k=key:self.maximize(k)).grid(row=0,column=3,rowspan=2,sticky="e")
            for j,sig in enumerate(signals):
                v=tk.BooleanVar(value=sig in defaults); self.checks[key,sig]=v
                label = {"pd_out":"PD stage out","pd_raw":"P+D","pd_p":"P","pd_d":"D","wheel_diff_ref":"Wheel Δ/2",
                         "gyro_enc":"Encoder yaw rate","gyro_resid_peak":"Peak difference","gyro_step_peak":"Peak gyro step",
                         "front_peak_l":"Left peak","front_peak_r":"Right peak"}.get(sig,sig)
                check=ttk.Checkbutton(bar,text=label,variable=v,style=f"Motion{j%len(self.colors)}.TCheckbutton")
                check.grid(row=j//3,column=j%3,sticky="w"); self.check_buttons[key,sig]=check
            c=tk.Canvas(f,bg="#101923",highlightthickness=0,width=280,height=135)
            c.pack(fill="both",expand=True);self.canvases[key]=c
            if key!="xy": c.bind("<Motion>",lambda e,k=key:self.inspect(e,k))
        self.shown=[]
    def maximize(self,key):
        self.expanded=None if self.expanded==key else key
        self.layout_key=None
    def reset(self):
        self.expanded=None; self.layout_key=None
        self.frozen=None;self.pause.configure(text="Pause view")
    def toggle(self):
        self.frozen=list(self.data.rows) if self.frozen is None else None
        self.pause.configure(text="Resume view" if self.frozen is not None else "Pause view")
    def inspect(self,event,key):
        if not self.shown: return
        c=self.canvases[key]
        frac=max(0,min(1,(event.x-48)/max(1,c.winfo_width()-58)))
        t=self.shown[0]["t"]+frac*(self.shown[-1]["t"]-self.shown[0]["t"])
        r=min(self.shown,key=lambda r:abs(r["t"]-t))
        keys=PLOTS[key][1]
        stage = {1: "Approach", 2: "Arc", 3: "Brake"}.get(r.get("turn_stage"))
        info = [f"t={r['t']:.3f}s"]
        if stage:
            info.append(stage)
        info.extend(f"{k}={r[k]:.1f}" for k in keys if k in r)
        self.cursor.set(" | ".join(info))
    def draw(self,mode=None,replay=False):
        if replay and self.data.kind=="DW":mode="Double Wall Forward"
        if mode=="Double Wall Forward":
            self.grid.pack_forget()
            if not self.dw_plot.frame.winfo_manager():self.dw_plot.frame.pack(fill="both",expand=True)
            self.dw_plot.draw(list(self.data.rows))
            return
        self.dw_plot.frame.pack_forget()
        if not self.grid.winfo_manager():self.grid.pack(fill="both",expand=True)
        if replay:
            mode={"ONEBOX":"1 Box Forward","HEADING":"MPU Heading Hold" if any(r.get("hold_only") for r in self.data.rows) else "1 Box Forward + MPU","PIVOT":"Pivot replay","MPU":"MPU Test","ENC":"Encoder Test","LIVE":"Encoder Test","TURN":"Motion Turn replay"}.get(self.data.kind)
        if mode!=self.mode:
            self.mode=mode; self.reset()
            if mode=="Encoder Test": self.checks["enc","count_L"].set(True); self.checks["enc","count_R"].set(True)
            elif (mode or "").startswith("Pivot "): self.checks["enc","norm_L"].set(True); self.checks["enc","norm_R"].set(True)
            if mode=="MPU Test": self.checks["angle","drift"].set(True)
            self.cursor.set("Move pointer over plot to inspect time")
        available=groups_for(mode,self.advanced.get())
        if self.expanded not in available: self.expanded=None
        shown_ids=(self.expanded,) if self.expanded else available
        if shown_ids!=self.layout_key:
            self.layout_key=shown_ids
            for f in self.frames.values(): f.grid_forget()
            for j in range(6): self.grid.rowconfigure(j,weight=0)
            for j,k in enumerate(shown_ids):
                self.grid.rowconfigure(j//2,weight=1,uniform="plot")
                self.frames[k].grid(row=j//2,column=j%2,columnspan=2 if self.expanded else 1,sticky="nsew",padx=3,pady=3)
        if not available:
            self.note.set("No motion plots for this mode"); self.shown=[]; return
        rows=self.frozen if self.frozen is not None else list(self.data.rows)
        self.note.set(metrics(rows))
        shown=rows
        if rows and self.window.get()!="All":
            span=float(self.window.get().split()[1])
            shown=[r for r in rows if r["t"]>=rows[-1]["t"]-span]
        self.shown=shown
        for key in shown_ids:
            c=self.canvases[key];c.delete("all");w,h=c.winfo_width(),c.winfo_height()
            if w<100 or h<60: continue
            if key=="xy":
                poses=[r for r in shown if "x_mm" in r]
                if not poses:
                    c.create_text(w/2,h/2,text="Awaiting MPU + encoder data",fill="#91a3b5");continue
                extent=max(2.0,max(max(abs(r["x_mm"]),abs(r["y_mm"])) for r in poses))
                scale=min(w-35,h-35)/(2*extent)
                px=lambda r:w/2+r["x_mm"]*scale
                py=lambda r:h/2-r["y_mm"]*scale
                c.create_line(10,h/2,w-10,h/2,fill="#405063")
                c.create_line(w/2,10,w/2,h-10,fill="#405063")
                coords=[v for r in poses for v in (px(r),py(r))]
                if len(coords)>=4:c.create_line(*coords,fill="#58c9ff",width=2)
                r=poses[-1];c.create_oval(px(r)-3,py(r)-3,px(r)+3,py(r)+3,fill="#ffcf65")
                c.create_text(8,8,anchor="nw",text=f"±{extent:.1f} mm | estimated",fill="#abc0d0");continue
            signals=PLOTS[key][1]
            for sig in signals:
                self.check_buttons[key,sig].configure(state="normal" if not rows or any(sig in r for r in rows) else "disabled")
            keys=[s for s in signals if self.checks[key,s].get()]
            vals=[r[k] for r in shown for k in keys if k in r]
            if not vals:
                c.create_text(w/2,h/2,text="Waiting for selected signals",fill="#91a3b5");continue
            lo,hi=min(0,min(vals)),max(0,max(vals))
            if hi-lo<1: hi=lo+1
            t0,t1=shown[0]["t"],shown[-1]["t"];span=max(.001,t1-t0)
            x=lambda t:48+(w-58)*(t-t0)/span
            y=lambda v:h-23-(h-42)*(v-lo)/(hi-lo)
            for v in (lo,(lo+hi)/2,hi):
                c.create_line(48,y(v),w-10,y(v),fill="#405063")
                c.create_text(44,y(v),anchor="e",text=f"{v:.1f}",fill="#abc0d0")
            last_phase=None
            for r in shown:
                phase=r.get("phase")
                if phase is not None and phase!=last_phase:
                    c.create_line(x(r["t"]),19,x(r["t"]),h-23,fill="#506173",dash=(2,4))
                    c.create_text(x(r["t"])+2,9,anchor="w",text={1:"ACC",2:"CRUISE",3:"DEC",4:"SETTLE",5:"END",6:"HOLD",7:"CORRECT"}.get(phase,""),fill="#abc0d0",font=("Consolas",8))
                last_phase=phase
            for k in keys:
                coords=[];color=self.colors[signals.index(k)%len(self.colors)]
                for r in shown:
                    if k in r: coords.extend((x(r["t"]),y(r[k])))
                    else:
                        if len(coords)>=4:c.create_line(*coords,fill=color,width=2)
                        coords=[]
                if len(coords)>=4:c.create_line(*coords,fill=color,width=2)
                elif len(coords)==2:c.create_oval(coords[0]-2,coords[1]-2,coords[0]+2,coords[1]+2,fill=color,outline="")
            c.create_text(48,h-8,anchor="w",text=f"{t0:.2f}s",fill="#abc0d0")
            c.create_text(w-10,h-8,anchor="e",text=f"{t1:.2f}s",fill="#abc0d0")
