#!/usr/bin/env python3
"""Save both 3D pointcloud map (.pcd) from FAST-LIO and 2D grid map (.yaml/.pgm) from SLAM / Nav2."""

import os
import sys
import time
import subprocess
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


def main():
    rclpy.init()
    node = Node('map_saver_client')

    pkg_share = os.environ.get('RANGER_ROOT', '/home/haha_hua/small_car')
    maps_dir = os.path.join(pkg_share, 'ros2_ws', 'src', 'ranger_nav', 'maps')
    os.makedirs(maps_dir, exist_ok=True)

    pcd_target = os.path.join(maps_dir, 'ranger_map.pcd')
    grid_prefix = os.path.join(maps_dir, 'ranger_map')

    print("=" * 60)
    print(">>> 正在保存地图数据 (3D 点云 PCD 地图 + 2D 占用栅格地图) <<<")
    print("=" * 60)

    # 1. 保存 3D PCD 点云地图 (通过 FAST-LIO /map_save 服务)
    print("\n[1/2] 正在请求 FAST-LIO 保存 3D 点云地图 (.pcd)...")
    client = node.create_client(Trigger, '/map_save')
    pcd_ok = False
    if not client.wait_for_service(timeout_sec=5.0):
        print("  [WARN] /map_save 服务未就绪，FAST-LIO 可能未运行或未开启 pcd_save_en。")
    else:
        req = Trigger.Request()
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        if future.done() and future.result() is not None:
            res = future.result()
            if res.success:
                print(f"  [SUCCESS] 3D 点云地图保存成功: {res.message}")
                pcd_ok = True
            else:
                print(f"  [FAIL] FAST-LIO 拒绝保存: {res.message}")
        else:
            print("  [FAIL] 调用 /map_save 超时！")

    # 2. 保存 2D 栅格地图 (通过 nav2_map_server map_saver_cli)
    print("\n[2/2] 正在通过 nav2_map_server 保存 2D 占用栅格地图 (.yaml / .pgm)...")
    try:
        cmd = [
            'ros2', 'run', 'nav2_map_server', 'map_saver_cli',
            '-f', grid_prefix,
            '--ros-args', '-p', 'save_map_timeout:=10.0'
        ]
        result = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=15)
        if result.returncode == 0:
            print("  [SUCCESS] 2D 栅格地图保存成功！")
        else:
            print(f"  [WARN] map_saver_cli 返回非0: {result.stderr.strip()}")
    except Exception as e:
        print(f"  [ERROR] 保存 2D 地图出错: {e}")

    # 3. 确保 install 目录下的软链接同步指向最新地图文件
    install_maps_dir = os.path.join(
        pkg_share, 'ros2_ws', 'install', 'ranger_nav', 'share', 'ranger_nav', 'maps'
    )
    if os.path.isdir(install_maps_dir):
        for fname in ('ranger_map.pcd', 'ranger_map.yaml', 'ranger_map.pgm'):
            src_f = os.path.join(maps_dir, fname)
            dst_f = os.path.join(install_maps_dir, fname)
            if os.path.exists(src_f) and not os.path.exists(dst_f):
                os.symlink(src_f, dst_f)

    # 4. 结果汇总
    print("\n" + "=" * 60)
    print("地图保存结果检查:")
    yaml_file = f"{grid_prefix}.yaml"
    pgm_file = f"{grid_prefix}.pgm"
    for path, desc in [(pcd_target, "3D PCD点云地图"), (yaml_file, "2D 地图元数据"), (pgm_file, "2D 栅格位图")]:
        if os.path.exists(path):
            sz = os.path.getsize(path) / 1024.0
            print(f"  ✓ {desc:16s}: {path} ({sz:.1f} KB)")
        else:
            print(f"  ✗ {desc:16s}: 文件不存在: {path}")
    print("=" * 60)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
