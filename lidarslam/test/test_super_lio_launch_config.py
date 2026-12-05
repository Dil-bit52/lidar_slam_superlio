# Copyright 2026 Sasaki
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Regression tests for the Super-LIO + graph_based_slam launch configuration."""

from __future__ import annotations

import ast
import importlib.util
import math
from pathlib import Path
import subprocess

import yaml


REPO_ROOT = Path(__file__).resolve().parents[2]
LAUNCH_PATH = REPO_ROOT / 'lidarslam' / 'launch' / 'super_lio_slam.launch.py'
RECORD_SCRIPT = REPO_ROOT / 'scripts' / 'record_backend_input.sh'


def _load_launch_module():
    spec = importlib.util.spec_from_file_location('super_lio_slam_launch', LAUNCH_PATH)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _parse_launch_ast() -> ast.Module:
    return ast.parse(LAUNCH_PATH.read_text(encoding='utf-8'))


def _constant_string(node: ast.AST) -> str | None:
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    return None


def _find_function(module: ast.Module, name: str) -> ast.FunctionDef:
    for node in module.body:
        if isinstance(node, ast.FunctionDef) and node.name == name:
            return node
    raise AssertionError(f'function not found: {name}')


def _find_declare_launch_argument_call(
    launch_description: ast.Call,
    argument_name: str,
) -> ast.Call:
    for item in launch_description.args[0].elts:
        if not isinstance(item, ast.Call):
            continue
        if not isinstance(item.func, ast.Name) or item.func.id != 'DeclareLaunchArgument':
            continue
        if item.args and _constant_string(item.args[0]) == argument_name:
            return item
    raise AssertionError(f'DeclareLaunchArgument not found: {argument_name}')


def _quat_close(q1: list[float], q2: list[float], tol: float = 1e-5) -> bool:
    dot = sum(a * b for a, b in zip(q1, q2))
    return abs(abs(dot) - 1.0) < tol


def test_default_topics_and_optional_overrides():
    """Super-LIO launch must use Super-LIO topics and keep optional overrides empty."""
    module = _parse_launch_ast()
    gen = _find_function(module, 'generate_launch_description')
    ret = next(node for node in gen.body if isinstance(node, ast.Return))
    assert isinstance(ret.value, ast.Call)

    expected_defaults = {
        'odom_topic': '/lio/odom_lidar',
        'deskewed_scan_topic': '/super_lio/deskewed_scan',
        'publish_static_tf': 'false',
        'use_rviz': 'false',
        'lidar_topic': '',
        'imu_topic': '',
        'publish_tf': '',
        'extrinsic_lidar2base_quat_xyzw_xyz': '',
        'adjacent_edge_info_weight': '',
        'use_scan_context': '',
    }
    for name, expected in expected_defaults.items():
        call = _find_declare_launch_argument_call(ret.value, name)
        default_kw = next(kw for kw in call.keywords if kw.arg == 'default_value')
        assert _constant_string(default_kw.value) == expected


def test_derive_portal_extrinsic_from_super_lio_yaml(tmp_path: Path):
    """Derived Portal T_B_L must match [0, 0, 0, 1, 0.94, 0, 1.98]."""
    mod = _load_launch_module()
    cfg = tmp_path / 'portal.yaml'
    cfg.write_text(
        yaml.safe_dump({
            '/**': {
                'ros__parameters': {
                    'lio.extrinsic.lidar_imu': [
                        -0.7487615433949861, 0.3606244584051393, -0.3,
                        0.7071067811865476, 0.7071067811865476, 0.0,
                        0.7071067811865476, -0.7071067811865476, 0.0,
                        0.0, 0.0, -1.0,
                    ],
                    'lio.extrinsic.odom_robo': [
                        1.2144543648263, 0.7844543648263, 1.68,
                        180.0, 0.0, 45.0,
                    ],
                },
            },
        }),
        encoding='utf-8',
    )
    ext = mod.derive_lidar2base_from_super_lio_yaml(str(cfg))
    assert ext is not None and len(ext) == 7
    assert _quat_close(ext[:4], [0.0, 0.0, 0.0, 1.0])
    assert math.isclose(ext[4], 0.94, abs_tol=1e-5)
    assert math.isclose(ext[5], 0.0, abs_tol=1e-5)
    assert math.isclose(ext[6], 1.98, abs_tol=1e-5)


def test_derive_nclt_extrinsic_from_super_lio_yaml(tmp_path: Path):
    """Derived NCLT T_B_L (trace ~ -1 flip) must match rko_lio_nclt.yaml."""
    mod = _load_launch_module()
    cfg = tmp_path / 'nclt.yaml'
    cfg.write_text(
        yaml.safe_dump({
            '/**': {
                'ros__parameters': {
                    'lio.extrinsic.lidar_imu': [
                        0.112, 0.176, -0.247,
                        -0.012269144492, -0.999920531721, -0.002897988138,
                        0.999825043040, -0.012308793181, 0.014084634196,
                        -0.014119185651, -0.002724674703, 0.999896607027,
                    ],
                    'lio.extrinsic.odom_robo': [
                        -0.11, 0.18, 0.71,
                        180.0, 0.0, 0.0,
                    ],
                },
            },
        }),
        encoding='utf-8',
    )
    ext = mod.derive_lidar2base_from_super_lio_yaml(str(cfg))
    assert ext is not None and len(ext) == 7
    q_exp = [0.70273, 0.71142, -0.003992, -0.00598]
    q_norm = math.sqrt(sum(v * v for v in q_exp))
    q_exp = [v / q_norm for v in q_exp]
    assert _quat_close(ext[:4], q_exp, tol=1e-5)
    assert math.isclose(ext[4], 0.002, abs_tol=1e-5)
    assert math.isclose(ext[5], 0.004, abs_tol=1e-5)
    assert math.isclose(ext[6], 0.957, abs_tol=1e-5)


def test_record_backend_input_script_syntax_and_flags():
    """record_backend_input.sh must accept --odom-topic and --cloud-topic."""
    syntax = subprocess.run(
        ['bash', '-n', str(RECORD_SCRIPT)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert syntax.returncode == 0, syntax.stderr
    help_run = subprocess.run(
        ['bash', str(RECORD_SCRIPT), '--help'],
        capture_output=True,
        text=True,
        check=False,
    )
    assert '--odom-topic' in help_run.stderr
    assert '--cloud-topic' in help_run.stderr
