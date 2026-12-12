# 사용: run_main.sh <이름>   (젯슨에서 실행됨)
source ~/miniconda3/etc/profile.d/conda.sh 2>/dev/null || source ~/anaconda3/etc/profile.d/conda.sh 2>/dev/null || source ~/miniforge3/etc/profile.d/conda.sh
conda activate lerobot
N=$1
if pgrep -f "[a]ct_telemetry_record|[l]erobot-record" >/dev/null; then echo BUSY; exit 1; fi
python - <<PY || exit 1
import scservo_sdk as scs, sys
ph = scs.PortHandler("/dev/ttyACM0"); ph.openPort(); ph.setBaudRate(1000000); pk = scs.PacketHandler(0)
R = [(719,3262),(730,3290),(873,3091),(922,3238),(1104,3594),(1335,2652)]
o = [round((pk.read2ByteTxRx(ph, i, 56)[0]-lo)/(hi-lo)*(100 if i==6 else 200) - (0 if i==6 else 100), 1) for i,(lo,hi) in enumerate(R, 1)]
ph.closePort(); print("start pose", o)
if not (o[1] < -90 and o[2] > 90 and o[5] < 10): print("NOT_START_POSE"); sys.exit(1)
PY
T=$(date +%H%M%S); B=~/eval_logs/${N}_$T; export TELEMETRY_CSV=$B.telemetry.csv
NSTEPS=100 TLIMIT=60 bash ~/eval3.sh ~/act_cube_to_box $N > $B.log 2>&1
echo BASE=$B; grep -E "ConnectionError|RuntimeError|frame save" $B.log | head -5; echo frames=$(ls $B.frames | wc -l)
find ~/.cache/huggingface/lerobot/yeonkk/eval_b2_${N}_$T -name "*.mp4" -size +10k | wc -l
python - <<PY
import pandas as pd
B="$B"; N=["shoulder_pan","shoulder_lift","elbow_flex","wrist_flex","wrist_roll","gripper"]
d=pd.read_csv(B+".telemetry.csv",on_bad_lines="skip"); a=pd.read_csv(B+".action.csv")
for n in N:
    for k in ("V","I"): d[f"{k}_{n}"]=pd.to_numeric(d[f"{k}_{n}"],errors="coerce")
d["Itot"]=d[[f"I_{n}" for n in N]].abs().sum(axis=1); d["Vmin"]=d[[f"V_{n}" for n in N]].min(axis=1)
print(len(d),"frames  Vmin",d.Vmin.min(),"Itot max",d.Itot.max())
o=pd.DataFrame({"t":(d.t-d.t.iloc[0]).round(1),"pan":d.pos_shoulder_pan,"lift":d.pos_shoulder_lift,"elb":d.pos_elbow_flex,"wfl":d.pos_wrist_flex,"grip":d.pos_gripper,"gCmd":a.gripper.reindex(d.index),"Itot":d.Itot,"Vmin":d.Vmin})
pd.set_option("display.width",200); print(o.iloc[::40].to_string())
PY
python - <<PY
import scservo_sdk as scs
ph = scs.PortHandler("/dev/ttyACM0"); ph.openPort(); ph.setBaudRate(1000000); pk = scs.PacketHandler(0)
print("torque", [pk.read1ByteTxRx(ph, i, 40)[0] for i in range(1, 7)], "temp", [pk.read1ByteTxRx(ph, i, 63)[0] for i in range(1, 7)])
ph.closePort()
PY
