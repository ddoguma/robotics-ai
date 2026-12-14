#!/bin/bash
# 사용법: bash ~/eval.sh <모델 폴더> <시도 이름> [추가 옵션]   (끝나면 기록을 HF에 자동 업로드)
export HF_DATASETS_CACHE=$HOME/my_hf_datasets_cache
POLICY=${1:?모델 폴더}; LABEL=${2:?시도 이름}; shift 2
CAM='{ wrist: {type: opencv, index_or_path: /dev/video0, width: 640, height: 480, fps: 25} }'
python ~/act_telemetry_record.py \
  --robot.type=so101_follower --robot.port=/dev/ttyACM0 --robot.id=follower --robot.cameras="$CAM" \
  --policy.path=$POLICY --policy.n_action_steps=${NSTEPS:-20} \
  --dataset.repo_id=yeonkk/eval_b2_${LABEL}_$(date +%H%M%S) \
  --dataset.single_task="Pick up the cube and place it in the box" \
  --dataset.fps=25 --dataset.num_episodes=1 --dataset.episode_time_s=${TLIMIT:-40} --dataset.reset_time_s=1 \
  --dataset.push_to_hub=false --display_data=false --play_sounds=false "$@"
echo "[업로드 중...]"
python - <<'PY'
import glob, os
from huggingface_hub import HfApi
api = HfApi(); user = api.whoami()["name"]; repo = f"{user}/eval_b2_debug"
api.create_repo(repo, repo_type="dataset", exist_ok=True)
done = {f.split("/")[0] for f in api.list_repo_files(repo, repo_type="dataset")}
for d in sorted(glob.glob(os.path.expanduser("~/.cache/huggingface/lerobot/yeonkk/eval_b2_*")), key=os.path.getmtime):
    n = os.path.basename(d)
    if n in done or not glob.glob(d + "/videos/**/*.mp4", recursive=True): continue
    api.upload_folder(repo_id=repo, folder_path=d, path_in_repo=n, repo_type="dataset", ignore_patterns=["images/*"])
    print("[업로드 완료]", n, "->", repo)
PY
