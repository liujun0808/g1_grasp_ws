#!/usr/bin/env bash
set -euo pipefail

root_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
model_dir="${root_dir}/src/g1_grasp_motion/models/g1_description"
mkdir -p "${model_dir}"

base_url="https://raw.githubusercontent.com/unitreerobotics/unitree_rl_gym/main/resources/robots/g1_description"
curl -L -o "${model_dir}/g1_29dof.urdf" "${base_url}/g1_29dof.urdf"
curl -L -o "${model_dir}/g1_29dof_rev_1_0.urdf" "${base_url}/g1_29dof_rev_1_0.urdf"
curl -L -o "${model_dir}/g1_29dof_with_hand.urdf" "${base_url}/g1_29dof_with_hand.urdf"

echo "Downloaded G1 URDF files to ${model_dir}"
