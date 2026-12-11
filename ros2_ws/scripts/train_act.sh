#!/usr/bin/env bash
set -e
source /home/liyong/miniconda3/etc/profile.d/conda.sh
conda activate lekiwi_act
cd /home/liyong/Projects/lekiwi-ros2-humble
exec lerobot-train --dataset.repo_id=local/lekiwi_person1 \
  --dataset.root=/home/liyong/Projects/lekiwi-ros2-humble/data/lekiwi_person1 --dataset.video_backend=pyav \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false \
  --output_dir=/home/liyong/Projects/lekiwi-ros2-humble/outputs/lekiwi_act --job_name=lekiwi_act \
  --batch_size=8 --steps=100000 --env_eval_freq=0 "$@"
