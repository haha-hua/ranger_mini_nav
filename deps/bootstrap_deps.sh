#!/usr/bin/env bash
# 一键拉取并锁定 small_car 的全部外部源码依赖，同时自动应用本地修复补丁。
# 适用于新机器（含 Ubuntu 24.04 + ROS 2 Jazzy）迁移。
#
# 用法：
#   ./deps/bootstrap_deps.sh
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PATCH_DIR="${ROOT}/deps/patches"

clone_and_checkout() {
  local dir="$1"
  local url="$2"
  local commit="$3"

  if [ ! -e "${dir}/.git" ]; then
    mkdir -p "$(dirname "${dir}")"
    echo "[deps] cloning ${url} -> ${dir}"
    git clone "${url}" "${dir}"
  else
    echo "[deps] exists: ${dir}"
  fi

  local cur
  cur="$(git -C "${dir}" rev-parse HEAD 2>/dev/null || true)"
  if [ "${cur}" != "${commit}" ]; then
    echo "[deps] checking out ${commit} in ${dir}"
    git -C "${dir}" fetch --all --tags || true
    git -C "${dir}" checkout "${commit}"
  fi
}

apply_patch_once() {
  local dir="$1"
  local patch="$2"
  local name
  name="$(basename "${patch}")"

  if git -C "${dir}" apply --check -R "${patch}" 2>/dev/null; then
    echo "[deps] patch already applied: ${name}"
    return 0
  fi
  echo "[deps] applying patch: ${name} -> ${dir}"
  git -C "${dir}" apply "${patch}"
}

# 1. ugv_sdk（同时已注册在 .gitmodules）
clone_and_checkout "${ROOT}/ugv_sdk" \
  "https://github.com/agilexrobotics/ugv_sdk.git" \
  "f2704eacdc90357078cd93ec60aae08bb4baab35"

# 2. third_party
clone_and_checkout "${ROOT}/third_party/patchwork-plusplus" \
  "https://github.com/url-kaist/patchwork-plusplus.git" \
  "3e6903a1d5537a4cc2ace897b0bbb98a92d6014c"

clone_and_checkout "${ROOT}/third_party/Livox-SDK2" \
  "https://github.com/Livox-SDK/Livox-SDK2.git" \
  "c0796f04c143143899c87a773d9f6b7136453c0b"

# 3. ref/pb_rm_simulation（含 FAST_LIO / icp_registration / livox_ros_driver2 / linefit / pointcloud_to_laserscan 等）
PB="${ROOT}/ref/pb_rm_simulation"
clone_and_checkout "${PB}" \
  "https://github.com/LihanChen2004/pb_rm_simulation.git" \
  "457cae56c33e2eb407ad412608b02e2c2c716286"

# 4. pb_rm_simulation 嵌套子仓库（精确锁定当时编译使用的 commit）
clone_and_checkout "${PB}/src/rm_driver/livox_ros_driver2" \
  "https://gitee.com/SMBU-POLARBEAR/livox_ros_driver2_humble.git" \
  "8cb0fa51e336bf8d89648a81ff1f54b98c625d28"

clone_and_checkout "${PB}/src/rm_localization/FAST_LIO" \
  "https://github.com/LihanChen2004/FAST_LIO.git" \
  "d43ba685e88e6da05178bdafde8d959cf00e0fad"

clone_and_checkout "${PB}/src/rm_localization/point_lio" \
  "https://github.com/LihanChen2004/Point-LIO.git" \
  "580226ca0e76a122167cc729631c2005efa8f593"

clone_and_checkout "${PB}/src/rm_navigation/costmap_converter" \
  "https://github.com/rst-tu-dortmund/costmap_converter.git" \
  "9565858432664e9cfe0b3556e1809336c4ab06d4"

# 5. 应用全部本地源码修改补丁
apply_patch_once "${PB}" "${PATCH_DIR}/pb_rm_simulation.patch"
apply_patch_once "${PB}/src/rm_driver/livox_ros_driver2" "${PATCH_DIR}/livox_ros_driver2.patch"
apply_patch_once "${PB}/src/rm_localization/FAST_LIO" "${PATCH_DIR}/FAST_LIO.patch"

echo "[deps] 完成！所有外部依赖与本地补丁均已就绪。"
echo "[deps] 备注：stash@{0} (wip-d435-camera) 已备份为 deps/patches/stash_wip_d435_camera.patch，不会自动应用。"
