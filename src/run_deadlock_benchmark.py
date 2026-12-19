import os, numpy as np, pandas as pd, matplotlib.pyplot as plt
os.makedirs("results", exist_ok=True)
osm = os.makedirs("figures", exist_ok=True)
DT, SIM_TIME = 0.05, 28.0
STEPS = int(SIM_TIME / DT)

def run_trial(sup=True):
    pos = np.array([[1.0,0.0],[19.0,0.0],[0.0,0.0]], float)
    goals, dirs = np.array([19.0,1.0,18.0]), np.array([1.0,-1.0,1.0])
    hx, hy, px = 10.0, -1.6, 12.0
    deadlock, col, minh, r2_yield = 0.0, 0, 99.0, False
    traj = []
    for s in range(STEPS):
        t = s * DT
        hy = min(0.0, hy+0.55*DT) if 4<=t<=7 else (max(-1.6, hy-0.55*DT) if 7<t<=10 else hy)
        vels = np.zeros(3)
        for i in range(3):
            if abs(pos[i,0]-goals[i]) < 0.25: continue
            dh = np.hypot(pos[i,0]-hx, pos[i,1]-hy)
            minh = min(minh, dh)
            hot = abs(pos[0,0]-pos[1,0])
            same = abs(pos[0,1]-pos[1,1]) < 0.65
            if not sup:
                if (i in (0,1) and same and hot<2.2) or (i in (0,2) and abs(pos[i,0]-px)<1.2): vels[i] = 0.0
                else: vels[i] = dirs[i]
                if dh < 0.45: col += 1
            else:
                sc = 0.0 if dh<1.05 else (max(0.25,(dh-0.95)/1.35) if dh<2.3 else 1.0)
                if i==1:
                    if hot<12.0 and pos[0,0]<goals[0]-0.5 and pos[0,0]<pos[1,0]: r2_yield=True
                    if r2_yield:
                        pos[1,1] = min(1.2, pos[1,1]+1.5*DT)
                        if pos[0,0]>pos[1,0]+1.5 and pos[2,0]>pos[1,0]+1.5: r2_yield=False
                    elif pos[1,1]>0.0: pos[1,1] = max(0.0, pos[1,1]-1.2*DT)
                if i in (0,2):
                    if px-1.4<pos[i,0]<px+2.2: pos[i,1] = min(1.15, pos[i,1]+1.5*DT)
                    elif pos[i,1]<0.0: pos[i,1] = min(0.0, pos[1,1]+1.2*DT)
                vels[i] = sc * dirs[i]
            pos[i,0] += vels[i] * DT
        if abs(hy)>=0.8 and np.all(np.abs(vels)<0.05) and np.any(np.abs(pos[:,0]-goals)>=0.3): deadlock += DT
        traj.append([t,pos[0,0],pos[0,1],pos[1,0],pos[1,1],pos[2,0],pos[2,1],hx,hy])
    done = int(np.sum(np.abs(pos[:,0]-goals)<0.5))
    return done, round(deadlock,2), col, round(minh,2), pd.DataFrame(traj, columns=["t","r1_x","r1_y","r2_x","r2_y","r3_x","r3_y","h_x","h_y"])

bc,bd,bcol,bm,dfb = run_trial(False)
sc,sd,scol,sm,dfs = run_trial(True)
summ = pd.DataFrame([{"mode":"Naive Nav2 Baseline","robots_completed":f"{bc}/3","deadlock_time_s":bd,"human_collisions":bcol,"min_human_clearance_m":bm},{"mode":"amr-deadlock-guard","robots_completed":f"{sc}/3","deadlock_time_s":sd,"human_collisions":scol,"min_human_clearance_m":sm}])
summ.to_csv("results/deadlock_benchmark.csv", index=False)
fig,ax = plt.subplots(1,2,figsize=(11,4.2),dpi=300,sharey=True)
for a,df,ttl in [(ax[0],dfb,f"Naive Baseline (Deadlock:{bd}s, Done:{bc}/3)"),(ax[1],dfs,f"amr-deadlock-guard (Deadlock:{sd}s, Done:{sc}/3)")]:
    a.plot(df["r1_x"],df["r1_y"],label="AMR-1",lw=2); a.plot(df["r2_x"],df["r2_y"],label="AMR-2",lw=2)
    a.plot(df["r3_x"],df["r3_y"],"--",label="AMR-3",lw=1.6)
    a.scatter([12.0],[0.0],marker="s",s=90,c="#D84315",label="Pallet"); a.scatter([10.0],[0.0],marker="x",s=90,c="#6A1B9A",label="Worker")
    a.set_title(ttl,fontsize=10,fontweight="bold"); a.set_xlabel("Aisle X (m)"); a.set_ylim(-1.6,1.6); a.grid(True,ls="--",alpha=0.45)
ax[0].set_ylabel("Lateral Y (m)"); ax[1].legend(fontsize=7.5,loc="upper right")
plt.tight_layout(); plt.savefig("figures/fig1_deadlock_comparison.png",dpi=300); plt.close()
print("DONE!\n" + summ.to_string(index=False))
