#!/usr/bin/env bash
# Isolated, opt-in scene_002 experiment. Does not modify production config/assets.
set -euo pipefail
cd "$(dirname "$0")/.."
LAB=${BLUR_LAB_ROOT:-/home/dataset-assist-0/3dgs_blur_lab}
RUN=${1:-$LAB/results/reproduce_$(date -u +%Y%m%dT%H%M%SZ)}
if [[ -e "$RUN" ]]; then echo "Refusing to overwrite $RUN" >&2; exit 1; fi
export CUDA_HOME="$LAB/cuda"
export PATH="$LAB/env/bin:$LAB/cuda/bin:$PATH"
export CPATH="$LAB/cuda/targets/x86_64-linux/include${CPATH:+:$CPATH}"
export LIBRARY_PATH="$LAB/cuda/targets/x86_64-linux/lib${LIBRARY_PATH:+:$LIBRARY_PATH}"
PLY=/home/dataset-assist-0/datasets/incoming/ply_scenes/scene_002/scene_002_citygaussian.ply
CONFIG=/home/dataset-assist-0/datasets/derived/scene002_paired_v2/scene_config.json
RAW_USDZ=/home/dataset-assist-0/datasets/derived/scene002_nurec/scene002.usdz
python -u -m tools_v8.blur_lab_download --tree config/gsfixer_model_tree.json \
  --output "$LAB/models/gsfixer-base" --endpoint "${GSFIXER_ENDPOINT:-https://huggingface.co}"
python -u -m tools_v8.blur_lab_capture --config "$CONFIG" --raw-usdz "$RAW_USDZ" --output "$RUN/E0_native"
python -u -m tools_v8.blur_lab_render --ply "$PLY" --manifest "$RUN/E0_native/manifest.json" --output "$RUN/E0_gsplat"
python -u -m tools_v8.blur_lab_infer --source "$LAB/third_party/GSFix3D-main" --model "$LAB/models/gsfixer-base" \
  --manifest "$RUN/E0_native/manifest.json" --images "$RUN/E0_gsplat" --output "$RUN/E3_gsfixer" --steps 4 --resolution 768
python -u -m tools_v8.blur_lab_distill --ply "$PLY" --manifest "$RUN/E0_native/manifest.json" \
  --baseline "$RUN/E0_gsplat" --fixed "$RUN/E3_gsfixer" --output "$RUN/E3_distilled" --steps 60
CANDIDATE="$RUN/E3_distilled/scene002_generated_appearance_UNVERIFIED.ply"
python -u -m tools_v8.blur_lab_render --ply "$CANDIDATE" --manifest "$RUN/E0_native/manifest.json" --output "$RUN/E3_reloaded" --depth
python -u -m tools_v8.blur_lab_evaluate --source "$PLY" --candidate "$CANDIDATE" --manifest "$RUN/E0_native/manifest.json" \
  --baseline "$RUN/E0_gsplat" --generated "$RUN/E3_gsfixer" --distilled "$RUN/E3_distilled/renders" \
  --reloaded "$RUN/E3_reloaded" --output "$RUN/E3_acceptance"
echo "Experiment saved at $RUN; manual visual review required. No production promotion."
