"""hil_serl action contract: env exposure, teleop validation, obs offsets, demo/snapshot checks, deploy."""
from __future__ import annotations

from _station_limits import station_limits, env_limits, tcp_box

import dataclasses
import json
import pickle
import warnings

import gymnasium as gym
import numpy as np
import pytest
import torch
from gymnasium import spaces
from gymnasium.vector.utils import batch_space

import real_world_rl.devices.claims as claims

from real_world_rl.contracts.action import demo_contract_of, read_contract_sidecar
from real_world_rl.envs.real_robot import RealRobotEnv, RealRobotEnvConfig
from real_world_rl.envs.real_robot.env import RealRobotVectorEnv
from real_world_rl.envs.wrappers.grasp_penalty import GraspPenaltyWrapper
from real_world_rl.envs.wrappers.obs_chain import apply_obs_chain, tcp_pose_quat_slice
from real_world_rl.envs.wrappers.rotvec_obs import RotvecObsWrapper
from real_world_rl.envs.wrappers.intervention import TeleopInterventionWrapper
from real_world_rl.training.demo_loading import load_demo_pkls


# -- fakes ----------------------------------------------------------------------------


class _ContractEnv(gym.Env):
    num_envs = 1

    def __init__(self, action_mode, arm_action_dim, gripper_in_action=True, num_joints=7):
        dim = arm_action_dim + int(gripper_in_action)
        self.single_action_space = spaces.Box(-1, 1, (dim,), dtype="float32")
        self.action_contract = {
            "action_mode": action_mode,
            "arm_action_dim": arm_action_dim,
            "gripper_in_action": gripper_in_action,
            "num_joints": num_joints,
        }
        self.step_actions = []

    def reset(self, **kwargs):
        return torch.zeros(1, 4), {}

    def step(self, action):
        self.step_actions.append(action)
        return torch.ones(1, 4), torch.tensor([0.0]), torch.tensor([False]), torch.tensor([False]), {}


class _Sample:
    def __init__(self, action, intervened=True):
        self.action = action
        self.intervened = intervened
        self.episode_end = False


class _Teleop:
    def __init__(self, samples=(), **declared):
        self._samples = list(samples)
        for key, value in declared.items():
            setattr(self, key, value)

    def reset(self):
        pass

    def poll(self):
        return self._samples.pop(0)


# -- env exposes its contract ----------------------------------------------------------


def _real_env(**overrides) -> RealRobotVectorEnv:
    config = RealRobotEnvConfig(robot={"type": "unused"}, **overrides)
    env = RealRobotEnv(config, robot=object())
    from real_world_rl.devices.limits import ArmLimits
    from real_world_rl.envs.real_robot.limits import merge_limits
    station = ArmLimits(joints=[[-10., 10.]]*7, tcp=tcp_box([-10.]*3+[10.]*3))
    env._effective_limits = merge_limits(station.to_dict(), config.limits)
    env._joint_limits = env._effective_limits.joints
    return RealRobotVectorEnv(env)


def _cartesian_contract_env(backend, semantics):
    limits = dict(safety_box_rpy_low=[0, -1, -1], safety_box_rpy_high=[3, 1, 1])
    return _real_env(cartesian_semantics=semantics, limits=env_limits(bounds=[-1] * 3 + [1] * 3), **limits)


@pytest.mark.parametrize("backend", ["real_robot"])
def test_serl_env_contract_rejects_current_data(backend):
    from real_world_rl.contracts.action import (
        experiment_contract_of, validate_experiment, validate_transitions_against_contract,
    )

    current = _cartesian_contract_env(backend, "current")
    serl = _cartesian_contract_env(backend, "serl")
    contract = demo_contract_of(serl)
    assert contract["experiment"]["cartesian_semantics"] == "serl"
    assert contract["experiment"]["serl"]["safety_box_rpy_low"] == [0, -1, -1]
    transitions = [{"action": np.zeros(7)}]
    with pytest.raises(ValueError, match="metadata|contract"):
        validate_transitions_against_contract(
            transitions, contract, source="current.pkl", saved=demo_contract_of(current),
        )
    with pytest.raises(ValueError, match="differs"):
        validate_experiment(current, experiment_contract_of(serl))
    with pytest.raises(ValueError, match="contract"):
        validate_transitions_against_contract(
            transitions, demo_contract_of(current), source="serl.pkl", saved=contract,
        )


@pytest.mark.parametrize("saved_mode", [None, "tracker"])
def test_serl_source_contract_rejects_legacy_or_tracker_control(saved_mode):
    import copy
    from real_world_rl.contracts.action import validate_transitions_against_contract
    from real_world_rl.training.env_building import teleop_control_spec
    from real_world_rl.training.entrypoints.hil_serl import HilSerlArgs

    expected = demo_contract_of(_cartesian_contract_env("real_robot", "serl"))
    expected["experiment"]["sources"] = {"teleop_control": teleop_control_spec(
        HilSerlArgs(teleop_device="spacemouse", spacemouse_mode="serl"),
    )}
    saved = copy.deepcopy(expected)
    if saved_mode is None:
        saved["experiment"]["sources"] = {}
    else:
        saved["experiment"]["sources"]["teleop_control"] = teleop_control_spec(
            HilSerlArgs(teleop_device="spacemouse"),
        )
    with pytest.raises(ValueError, match="teleop_control|experiment"):
        validate_transitions_against_contract([], expected, source="different-mode.pkl", saved=saved)


@pytest.mark.parametrize("backend", ["real_robot"])
def test_serl_contract_rejects_missing_or_legacy_semantics(backend):
    from real_world_rl.contracts.action import validate_experiment, validate_transitions_against_contract

    env = _cartesian_contract_env(backend, "serl")
    expected = demo_contract_of(env)
    for saved in (None, {key: value for key, value in expected.items() if key != "experiment"}):
        with pytest.raises(ValueError, match="metadata"):
            validate_transitions_against_contract([], expected, source="legacy.pkl", saved=saved)
    with pytest.raises(ValueError, match="metadata"):
        validate_experiment(env, None)


@pytest.mark.parametrize("backend", ["real_robot"])
@pytest.mark.parametrize("key,value", [
    ("tcp_low", [-0.5, -1, -1]),
    ("safety_box_rpy_low", [0.1, -1, -1]),
    ("safety_box_rpy_high", [2.9, 1, 1]),
    ("gripper_action_scale", 0.5), ("gripper_sleep_s", 0.7),
])
def test_serl_contract_compares_pose_limits_and_gripper_semantics(backend, key, value):
    import copy
    from real_world_rl.contracts.action import validate_transitions_against_contract

    expected = demo_contract_of(_cartesian_contract_env(backend, "serl"))
    saved = copy.deepcopy(expected)
    if key == "tcp_low":
        saved["experiment"]["limits"]["tcp"]["low"] = value
    else:
        saved["experiment"]["serl"][key] = value
    with pytest.raises(ValueError, match="experiment"):
        validate_transitions_against_contract([], expected, source="different.pkl", saved=saved)


@pytest.mark.parametrize("backend", ["real_robot"])
def test_serl_contract_sidecar_round_trips(backend, tmp_path):
    from real_world_rl.contracts.action import validate_transitions_against_contract, write_contract_sidecar

    expected = demo_contract_of(_cartesian_contract_env(backend, "serl"))
    path = tmp_path / "serl.pkl"
    write_contract_sidecar(path, expected)
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        validate_transitions_against_contract(
            [{"action": np.zeros(7)}], expected, source=str(path), saved=read_contract_sidecar(path),
        )
    assert not caught


@pytest.mark.parametrize(
    "overrides, arm_dim, total",
    [
        (dict(), 6, 7),
        (dict(action_mode="joint_delta"), 7, 8),
        (dict(action_mode="joint_delta", num_joints=6), 6, 7),
        (dict(gripper_in_action=False), 6, 6),
    ],
)
def test_real_robot_env_exposes_action_contract(overrides, arm_dim, total):
    env = _real_env(**overrides)
    assert env.arm_action_dim == arm_dim and env.single_action_space.shape == (total,)
    contract = env.get_wrapper_attr("action_contract")
    assert contract == env.env.action_contract
    assert contract["action_mode"] == env.action_mode == env.env.config.action_mode
    assert contract["gripper_in_action"] is env.gripper_in_action
    assert contract["arm_action_dim"] == arm_dim
    assert set(contract) >= {
        "num_joints", "joint_limits", "xyz_scale_m", "rot_scale_rad", "joint_scale_rad", "state_fields",
    }


# -- teleop validation ----------------------------------------------------------------


def test_teleop_accepts_cartesian_delta_with_gripper():
    env = _ContractEnv("cartesian_delta", 6)
    wrapped = TeleopInterventionWrapper(env, teleop=_Teleop([_Sample(np.full(7, 3.0))]))
    wrapped.step(torch.zeros(1, 7))
    assert env.step_actions[0].shape == (1, 7)


def test_teleop_without_contract_env_uses_legacy_cartesian_convention():
    class _Bare(gym.Env):
        num_envs = 1

    TeleopInterventionWrapper(_Bare(), teleop=_Teleop())


def test_teleop_rejects_franka_joint_delta_env_and_names_both_modes():
    env = _ContractEnv("joint_delta", 7)  # 8-D
    with pytest.raises(ValueError) as error:
        TeleopInterventionWrapper(env, teleop=_Teleop())
    message = str(error.value)
    assert "cartesian_delta" in message and "joint_delta" in message
    assert "7-D" in message and "8" in message
    assert "--real_robot.action_mode cartesian_delta" in message


def test_teleop_rejects_piper_joint_delta_even_though_widths_match():
    env = _ContractEnv("joint_delta", 6, num_joints=6)  # 7-D, same width as cartesian + gripper
    assert env.single_action_space.shape == (7,)
    with pytest.raises(ValueError, match="joint_delta"):
        TeleopInterventionWrapper(env, teleop=_Teleop())


def test_teleop_supports_env_without_gripper_in_action():
    env = _ContractEnv("cartesian_delta", 6, gripper_in_action=False)
    wrapped = TeleopInterventionWrapper(env, teleop=_Teleop(has_gripper=False))
    assert wrapped._num_grippers == 0


def test_teleop_rejects_same_mode_width_mismatch():
    env = _ContractEnv("cartesian_delta", 6)
    with pytest.raises(ValueError, match="6-D actions"):
        TeleopInterventionWrapper(env, teleop=_Teleop(has_gripper=False))


def test_declared_joint_abs_teleop_is_accepted_and_intervene_action_has_env_shape():
    env = _ContractEnv("joint_abs", 6, num_joints=6)
    teleop = _Teleop(
        [_Sample(np.full(7, 0.5, dtype=np.float32))],
        action_mode="joint_abs", arm_action_dim=6, has_gripper=True,
    )
    wrapped = TeleopInterventionWrapper(env, teleop=teleop)
    _, _, _, _, info = wrapped.step(torch.zeros(1, 7))
    assert info["intervene_action"].shape == (1, 7)
    assert env.step_actions[0].shape == (1, 7)


def test_teleop_over_real_robot_vector_env_checks_action_mode():
    TeleopInterventionWrapper(_real_env(), teleop=_Teleop())
    with pytest.raises(ValueError, match="joint_delta"):
        TeleopInterventionWrapper(_real_env(action_mode="joint_delta", num_joints=6), teleop=_Teleop())
    wrapped = TeleopInterventionWrapper(_real_env(gripper_in_action=False), teleop=_Teleop(has_gripper=False))
    assert wrapped._num_grippers == 0


# -- observation offsets ---------------------------------------------------------------


def test_tcp_pose_quat_slice_follows_state_field_offsets():
    config = RealRobotEnvConfig(
        remote="h:1", num_joints=6, state_fields=("joint_pos", "tcp_pose", "gripper_pos")
    )
    assert tcp_pose_quat_slice(config) == (9, 13)
    assert tcp_pose_quat_slice(dataclasses.replace(config, state_fields=("tcp_pose", "joint_pos"))) == (3, 7)
    assert tcp_pose_quat_slice(dataclasses.replace(config, state_fields=("joint_pos",))) is None


class _StateEnv(gym.Env):
    num_envs = 1

    def __init__(self, state_dim):
        self.single_observation_space = spaces.Dict(
            {"state": spaces.Box(-np.inf, np.inf, (state_dim,), dtype="float32")}
        )
        self.observation_space = batch_space(self.single_observation_space, 1)


def test_rotvec_obs_uses_computed_offset_and_drops_one_dim():
    config = RealRobotEnvConfig(
        remote="h:1", num_joints=6, state_fields=("joint_pos", "tcp_pose", "gripper_pos")
    )
    env = apply_obs_chain(
        _StateEnv(14), frame_stack=1, image_keys=(), convert_obs_rotation=True,
        quat_slice=tcp_pose_quat_slice(config),
    )
    assert isinstance(env, RotvecObsWrapper)
    assert env.single_observation_space["state"].shape == (13,)
    state = torch.zeros(1, 14)
    state[:, 9:13] = torch.tensor([0.0, 0.0, 0.0, 1.0])  # identity quaternion at joint_pos(6)+xyz(3)
    state[:, 6:9] = 5.0
    converted = env.observation({"state": state})["state"]
    assert converted.shape == (1, 13)
    assert torch.all(converted[:, 6:9] == 5.0) and torch.allclose(converted[:, 9:12], torch.zeros(1, 3))


def test_obs_chain_warns_and_skips_without_tcp_pose(caplog):
    with caplog.at_level("WARNING"):
        env = apply_obs_chain(
            _StateEnv(6), frame_stack=1, image_keys=(), convert_obs_rotation=True, quat_slice=None
        )
    assert not isinstance(env, RotvecObsWrapper)
    assert "convert_obs_rotation skipped" in caplog.text


# -- grasp penalty / algorithm smoke ---------------------------------------------------


@pytest.mark.parametrize("width", [7, 8])
def test_grasp_penalty_reads_last_dim_for_joint_action_widths(width):
    class _Env(gym.Env):
        num_envs = 1

        def reset(self, **kwargs):
            return torch.zeros(1, 4), {}

        def step(self, action):
            return torch.ones(1, 4), torch.tensor([1.0]), torch.tensor([False]), torch.tensor([False]), {}

    wrapped = GraspPenaltyWrapper(_Env(), penalty=-0.05)
    wrapped.reset()
    open_action, closed_action = torch.zeros(1, width), torch.zeros(1, width)
    open_action[..., -1], closed_action[..., -1] = -1.0, 1.0
    open_action[..., 0] = 1.0  # a non-gripper dim flipping must not matter
    wrapped.step(open_action)
    _, _, _, _, info_same = wrapped.step(open_action)
    _, _, _, _, info_flip = wrapped.step(closed_action)
    assert info_same["grasp_penalty"].item() == 0.0
    assert info_flip["grasp_penalty"].item() == pytest.approx(-0.05)


class _SmokeVecEnv:
    num_envs = 1

    def __init__(self, action_dim):
        self.single_observation_space = spaces.Dict(
            {"state": spaces.Box(-1.0, 1.0, (4,), dtype=np.float32)}
        )
        self.single_action_space = spaces.Box(-1.0, 1.0, (action_dim,), dtype=np.float32)
        self.observation_space = batch_space(self.single_observation_space, 1)
        self.action_space = batch_space(self.single_action_space, 1)

    def reset(self, seed=None):
        return {"state": torch.zeros(1, 4)}, {}

    def step(self, actions):
        assert actions.shape == (1, self.single_action_space.shape[0])
        return (
            {"state": torch.randn(1, 4)}, torch.ones(1),
            torch.zeros(1, dtype=torch.bool), torch.zeros(1, dtype=torch.bool), {},
        )

    def close(self):
        return None


@pytest.mark.parametrize("action_dim", [7, 8], ids=["piper_6+1", "franka_7+1"])
def test_build_rlpd_hybrid_trains_one_update_on_joint_action_widths(action_dim):
    from rl_garden.training.online.entrypoints.rlpd_hybrid import (
        RLPDHybridArgs,
        build_rlpd_hybrid,
    )

    args = RLPDHybridArgs(
        num_envs=1, buffer_size=64, buffer_device="cpu", batch_size=8, learning_starts=1,
        net_arch=(8, 8), discrete_hidden_dim=8,
    )
    agent = build_rlpd_hybrid(args, _SmokeVecEnv(action_dim), None, logger=None, checkpoint_dir=None)
    agent.learn(total_timesteps=16)
    assert agent._global_step >= 16
    action = agent.policy.predict({"state": torch.zeros(1, 4, device=agent.device)}, deterministic=True)
    assert action.shape == (1, action_dim)


# -- demo / snapshot contract ----------------------------------------------------------

_CART = {"action_mode": "cartesian_delta", "arm_action_dim": 6, "gripper_in_action": True, "num_joints": 7}
_PIPER_JOINT = {"action_mode": "joint_delta", "arm_action_dim": 6, "gripper_in_action": True, "num_joints": 6}


def _write_pkl(path, action_dim, count=2, meta=None):
    transitions = [
        {
            "obs": {"state": torch.zeros(1, 4)}, "next_obs": {"state": torch.zeros(1, 4)},
            "action": torch.zeros(1, action_dim), "reward": torch.zeros(1), "done": torch.zeros(1),
        }
        for _ in range(count)
    ]
    with open(path, "wb") as f:
        pickle.dump(transitions, f)
    if meta is not None:
        path.with_suffix(".contract.json").write_text(json.dumps(meta), encoding="utf-8")


def test_demo_contract_of_env_subset_or_none():
    assert demo_contract_of(_ContractEnv("cartesian_delta", 6)) == _CART
    assert demo_contract_of(gym.Env()) is None


def test_load_demo_pkls_rejects_wrong_action_dim(tmp_path):
    _write_pkl(tmp_path / "a.pkl", action_dim=8)
    with pytest.raises(ValueError, match="action dim 8.*expects 7"):
        load_demo_pkls([str(tmp_path / "*.pkl")], lambda *a, **k: None, "cpu", expected_contract=_CART)


def test_load_demo_pkls_rejects_same_width_different_action_mode(tmp_path):
    _write_pkl(tmp_path / "a.pkl", action_dim=7, meta=_PIPER_JOINT)
    with pytest.raises(ValueError) as error:
        load_demo_pkls([str(tmp_path / "*.pkl")], lambda *a, **k: None, "cpu", expected_contract=_CART)
    assert "joint_delta" in str(error.value) and "cartesian_delta" in str(error.value)


def test_load_demo_pkls_accepts_matching_meta_without_warning(tmp_path):
    _write_pkl(tmp_path / "a.pkl", action_dim=7, meta=_CART)
    added = []
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        count = load_demo_pkls(
            [str(tmp_path / "*.pkl")], lambda *a, **k: added.append(a), "cpu", expected_contract=_CART
        )
    assert count == 2 == len(added)


def test_load_demo_pkls_warns_for_legacy_pkl_without_meta_but_loads(tmp_path):
    _write_pkl(tmp_path / "a.pkl", action_dim=7)
    with pytest.warns(UserWarning, match="no action-contract metadata"):
        count = load_demo_pkls(
            [str(tmp_path / "*.pkl")], lambda *a, **k: None, "cpu", expected_contract=_CART
        )
    assert count == 2


def test_load_demo_pkls_without_expected_contract_is_unchanged(tmp_path):
    _write_pkl(tmp_path / "a.pkl", action_dim=99)
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assert load_demo_pkls([str(tmp_path / "*.pkl")], lambda *a, **k: None, "cpu") == 2


def _learner_agent(action_dim=3):
    from rl_garden.algorithms.rlpd_hybrid import RLPDHybrid

    class _Env(_SmokeVecEnv):
        pass

    agent = RLPDHybrid(
        env=_Env(action_dim), device="cpu", buffer_device="cpu", buffer_size=32, batch_size=4,
        learning_starts=1, training_freq=4, eval_freq=0, log_freq=0, net_arch=[8], discrete_hidden_dim=8,
    )
    agent.init_demo_buffer(buffer_size=16, demo_data_ratio=0.5)
    return agent


_SMALL_CART = {"action_mode": "cartesian_delta", "arm_action_dim": 2, "gripper_in_action": True, "num_joints": 7}
_SMALL_JOINT = {"action_mode": "joint_delta", "arm_action_dim": 2, "gripper_in_action": True, "num_joints": 2}


def _learner_transition(intervened):
    return {
        "obs": {"state": torch.zeros(1, 4)}, "next_obs": {"state": torch.zeros(1, 4)},
        "action": torch.zeros(1, 3), "reward": torch.ones(1), "done": torch.zeros(1, dtype=torch.bool),
        "intervened": intervened,
    }


def test_learner_snapshots_carry_contract_and_reload_validates_it(tmp_path):
    from real_world_rl.loops.hil_serl import HilSerlLearnerLoop

    loop = HilSerlLearnerLoop(
        _learner_agent(), "127.0.0.1", 0, checkpoint_dir=str(tmp_path), buffer_period=2,
        action_contract=_SMALL_CART,
    )
    loop._on_transition(_learner_transition(False))
    loop._on_transition(_learner_transition(True))
    (online_pkl,) = (tmp_path / "buffer").glob("*.pkl")
    assert read_contract_sidecar(online_pkl) == _SMALL_CART

    reloaded = HilSerlLearnerLoop(
        _learner_agent(), "127.0.0.1", 0, checkpoint_dir=str(tmp_path), buffer_period=2,
        action_contract=_SMALL_CART,
    )
    assert reloaded.received_transitions == 2

    with pytest.raises(ValueError, match="joint_delta"):
        HilSerlLearnerLoop(
            _learner_agent(), "127.0.0.1", 0, checkpoint_dir=str(tmp_path), buffer_period=2,
            action_contract=_SMALL_JOINT,
        )
    wrong_dim = dict(_SMALL_CART, arm_action_dim=6)
    with pytest.raises(ValueError, match="arm_action_dim"):
        HilSerlLearnerLoop(
            _learner_agent(), "127.0.0.1", 0, checkpoint_dir=str(tmp_path), buffer_period=2,
            action_contract=wrong_dim,
        )


def test_learner_demo_dataset_paths_are_validated(tmp_path):
    from real_world_rl.loops.hil_serl import HilSerlLearnerLoop

    _write_pkl(tmp_path / "demo.pkl", action_dim=8)
    with pytest.raises(ValueError, match="action dim 8"):
        HilSerlLearnerLoop(
            _learner_agent(), "127.0.0.1", 0, checkpoint_dir=str(tmp_path / "ckpt"),
            demo_dataset_paths=[str(tmp_path / "demo.pkl")], action_contract=_SMALL_CART,
        )


# -- deploy contract -------------------------------------------------------------------

FAKE_FRANKA = {"limits": station_limits(), "type": "franka", "arm_backend": "fake", "gripper": {"backend": "fake"}}


@pytest.fixture
def _claim_dir(tmp_path, monkeypatch):
    monkeypatch.setattr(claims, "_DEFAULT_LOCK_DIR", tmp_path / "claims")


def _training(real_robot=None, **extra):
    import types

    return types.SimpleNamespace(real_robot=real_robot, **extra)


def _deploy_args(**real_robot_overrides):
    from real_world_rl.deploy.checkpoint import DeployArgs

    return DeployArgs(
        checkpoint="unused.pt",
        real_robot=RealRobotEnvConfig(robot=FAKE_FRANKA, **real_robot_overrides),
    )


def test_deploy_cli_contract_conflict_with_training_raises_listing_both_sides():
    from real_world_rl.deploy.checkpoint import resolve_deploy_robot_config

    trained = RealRobotEnvConfig(remote="h:1", action_mode="joint_delta", num_joints=7)
    args = _deploy_args(action_mode="joint_abs", limits=env_limits(joints=[[-1.0, 1.0]] * 7))
    with pytest.raises(ValueError) as error:
        resolve_deploy_robot_config(args, _training(trained))
    message = str(error.value)
    assert "action_mode" in message and "joint_delta" in message and "joint_abs" in message


def test_deploy_default_cli_adopts_training_contract_and_keeps_connection_fields():
    from real_world_rl.deploy.checkpoint import resolve_deploy_robot_config

    trained = RealRobotEnvConfig(
        remote="train-host:1", token="secret", action_mode="joint_delta", num_joints=6,
        gripper_in_action=True, state_fields=("joint_pos", "tcp_pose"), control_hz=5.0,
        xyz_scale_m=0.01,
    )
    args = _deploy_args(home_joints=[0.0] * 6, num_joints=6)
    resolved = resolve_deploy_robot_config(args, _training(trained))
    assert resolved.action_mode == "joint_delta" and resolved.num_joints == 6
    assert resolved.state_fields == ("joint_pos", "tcp_pose")
    assert resolved.control_hz == 5.0 and resolved.xyz_scale_m == 0.01
    assert resolved.robot == FAKE_FRANKA and resolved.remote is None and resolved.token is None
    assert resolved.home_joints == [0.0] * 6


def test_deploy_cli_agreeing_with_training_is_accepted():
    from real_world_rl.deploy.checkpoint import resolve_deploy_robot_config

    trained = RealRobotEnvConfig(remote="h:1", action_mode="joint_delta")
    resolved = resolve_deploy_robot_config(_deploy_args(action_mode="joint_delta"), _training(trained))
    assert resolved.action_mode == "joint_delta"


def test_deploy_without_training_real_robot_falls_back_to_cli_with_warning(caplog):
    from real_world_rl.deploy.checkpoint import resolve_deploy_robot_config

    args = _deploy_args(action_mode="joint_delta")
    with caplog.at_level("WARNING"):
        assert resolve_deploy_robot_config(args, _training(None)) is args.real_robot
    assert "no real_robot section" in caplog.text


def test_restore_training_args_reads_real_robot_and_rotvec_from_persisted_config(tmp_path):
    """persist_resolved_config -> config.json -> restore_training_args round trip."""
    from rl_garden.common.resolved_config import persist_resolved_config
    from real_world_rl.deploy.checkpoint import DeployArgs, restore_training_args
    from real_world_rl.training.entrypoints.hil_serl import HilSerlArgs

    trained = RealRobotEnvConfig(
        remote="h:1", token="t", action_mode="joint_delta", num_joints=6, image_size=(16, 16),
        state_fields=("joint_pos", "tcp_pose"), limits=env_limits(joints=[[-1.0, 1.0]] * 6),
    )
    persist_resolved_config(
        HilSerlArgs(env_backend="real_robot", real_robot=trained, convert_obs_rotation=True),
        training_phase="real_world", algorithm="hil_serl", run_name="run", log_dir=str(tmp_path),
    )
    checkpoint = tmp_path / "run" / "checkpoints" / "checkpoint_0.pt"
    checkpoint.parent.mkdir()
    torch.save({"metadata": {}}, checkpoint)

    restored = restore_training_args(DeployArgs(checkpoint=str(checkpoint), algo="rlpd_hybrid"))
    assert restored.real_robot == trained
    assert restored.convert_obs_rotation is True
    assert restored.obs.frame_stack == 1


def test_deploy_env_replays_rotvec_so_observation_matches_training_agent(tmp_path, _claim_dir):
    from rl_garden.common.resolved_config import persist_resolved_config
    from rl_garden.training.online.entrypoints.rlpd import RLPDArgs, build_rlpd
    from real_world_rl.deploy.checkpoint import (
        DeployArgs, build_deploy_env, restore_policy, restore_training_args,
    )
    from real_world_rl.training.entrypoints.hil_serl import HilSerlArgs

    trained = RealRobotEnvConfig(robot=FAKE_FRANKA, home_joints=[0.0] * 7, reset_settle_s=0.0)
    persist_resolved_config(
        HilSerlArgs(env_backend="real_robot", real_robot=trained, convert_obs_rotation=True),
        training_phase="real_world", algorithm="hil_serl", run_name="run", log_dir=str(tmp_path),
    )
    checkpoint = tmp_path / "run" / "checkpoints" / "checkpoint_0.pt"
    checkpoint.parent.mkdir()
    # Deploy CLI knows only the connection (default contract fields).
    args = DeployArgs(checkpoint=str(checkpoint), real_robot=trained)

    training_args = RLPDArgs(num_envs=1, num_eval_envs=1, buffer_size=8, buffer_device="cpu")
    training_args.real_robot = trained
    training_args.convert_obs_rotation = True
    train_env = build_deploy_env(args, training_args)
    assert train_env.single_observation_space["state"].shape == (33,)  # 34 raw - 1 (quat -> rotvec)
    saved = build_rlpd(training_args, train_env, None, logger=None, checkpoint_dir=None)
    saved.save(checkpoint)
    train_env.close()

    restored = restore_training_args(args)
    env = build_deploy_env(args, restored)
    try:
        assert env.single_observation_space["state"].shape == (33,)
        restore_policy(args, restored, env)  # no shape mismatch in agent.load
    finally:
        env.close()


# -- sidecar carries limits/scales/state_fields (M1) ------------------------------------


def _joint_abs_contract(**overrides):
    config = dict(action_mode="joint_abs", limits=env_limits(joints=[[-1.0, 1.0]] * 7))
    config.update(overrides)
    return demo_contract_of(_real_env(**config))


def test_sidecar_from_real_env_contract_round_trips_without_warning(tmp_path):
    from real_world_rl.contracts.action import write_contract_sidecar

    contract = _joint_abs_contract()
    assert set(contract) >= {"joint_limits", "xyz_scale_m", "rot_scale_rad", "joint_scale_rad", "state_fields"}
    _write_pkl(tmp_path / "a.pkl", action_dim=8)
    write_contract_sidecar(tmp_path / "a.pkl", contract)
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        count = load_demo_pkls(
            [str(tmp_path / "*.pkl")], lambda *a, **k: None, "cpu", expected_contract=contract
        )
    assert count == 2


@pytest.mark.parametrize(
    "field, recorded, replayed",
    [
        ("limits", dict(limits=env_limits(joints=[[-1.0, 1.0]] * 7)), dict(limits=env_limits(joints=[[-2.0, 2.0]] * 7))),
        ("joint_scale_rad", dict(joint_scale_rad=0.05), dict(joint_scale_rad=0.1)),
        ("xyz_scale_m", dict(xyz_scale_m=0.02), dict(xyz_scale_m=0.05)),
        (
            "state_fields",
            dict(state_fields=("joint_pos", "gripper_pos")),
            dict(state_fields=("gripper_pos", "joint_pos")),
        ),
    ],
)
def test_sidecar_physical_field_mismatch_raises_naming_both_values(tmp_path, field, recorded, replayed):
    from real_world_rl.contracts.action import write_contract_sidecar

    _write_pkl(tmp_path / "a.pkl", action_dim=8)
    write_contract_sidecar(tmp_path / "a.pkl", _joint_abs_contract(**recorded))
    with pytest.raises(ValueError) as error:
        load_demo_pkls(
            [str(tmp_path / "*.pkl")], lambda *a, **k: None, "cpu",
            expected_contract=_joint_abs_contract(**replayed),
        )
    message = str(error.value)
    assert f"{field}: recorded=" in message and "env=" in message


def test_sidecar_float_scales_compare_with_tolerance(tmp_path):
    from real_world_rl.contracts.action import write_contract_sidecar

    _write_pkl(tmp_path / "a.pkl", action_dim=8)
    write_contract_sidecar(tmp_path / "a.pkl", _joint_abs_contract(joint_scale_rad=0.05))
    load_demo_pkls(
        [str(tmp_path / "*.pkl")], lambda *a, **k: None, "cpu",
        expected_contract=_joint_abs_contract(joint_scale_rad=0.05 + 1e-12),
    )


def test_old_sidecar_without_physical_fields_is_checked_on_its_keys_and_warns(tmp_path):
    cart = demo_contract_of(_real_env())
    _write_pkl(tmp_path / "a.pkl", action_dim=7, meta=_CART)
    with pytest.warns(UserWarning, match="predates"):
        count = load_demo_pkls(
            [str(tmp_path / "*.pkl")], lambda *a, **k: None, "cpu", expected_contract=cart
        )
    assert count == 2
    _write_pkl(tmp_path / "a.pkl", action_dim=7, meta=_PIPER_JOINT)
    with pytest.raises(ValueError, match="joint_delta"):
        load_demo_pkls([str(tmp_path / "*.pkl")], lambda *a, **k: None, "cpu", expected_contract=cart)


# -- deploy restores classifier_image_keys (M2) -----------------------------------------


class _TwoCameraEnv(gym.Env):
    num_envs = 1

    def __init__(self):
        image = spaces.Box(0, 255, (8, 8, 3), dtype=np.uint8)
        self.single_observation_space = spaces.Dict(
            {"state": spaces.Box(-np.inf, np.inf, (4,), dtype=np.float32), "wrist": image, "front": image}
        )
        self.single_action_space = spaces.Box(-1, 1, (7,), dtype=np.float32)


def test_deploy_restores_classifier_image_keys_so_frame_stacking_matches_training(tmp_path):
    from rl_garden.common.resolved_config import persist_resolved_config
    from real_world_rl.deploy.checkpoint import DeployArgs, restore_training_args
    from real_world_rl.training.entrypoints.hil_serl import HilSerlArgs

    trained_args = HilSerlArgs(
        env_backend="real_robot",
        real_robot=RealRobotEnvConfig(remote="h:1", image_size=(8, 8)),
        classifier_image_keys=("wrist",),
    )
    persist_resolved_config(
        trained_args, training_phase="real_world", algorithm="hil_serl", run_name="run", log_dir=str(tmp_path)
    )
    checkpoint = tmp_path / "run" / "checkpoints" / "checkpoint_0.pt"
    checkpoint.parent.mkdir()
    torch.save({"metadata": {}}, checkpoint)

    restored = restore_training_args(DeployArgs(checkpoint=str(checkpoint), algo="rlpd_hybrid"))
    assert tuple(restored.classifier_image_keys) == ("wrist",)

    def stacked_space(image_keys):
        env = apply_obs_chain(
            _TwoCameraEnv(), frame_stack=3, image_keys=image_keys, convert_obs_rotation=False, quat_slice=None
        )
        return {key: space.shape for key, space in env.single_observation_space.spaces.items()}

    deployed = stacked_space(restored.classifier_image_keys)
    assert deployed == stacked_space(trained_args.classifier_image_keys)
    assert deployed["wrist"] == (3, 8, 8, 3) and deployed["front"] == (8, 8, 3)


# -- deploy env requires the joint_abs step limit (H1) ----------------------------------


@pytest.mark.parametrize("device_step_limit", [False, True])
def test_deploy_joint_abs_requires_device_joint_step_limit(_claim_dir, device_step_limit):
    from real_world_rl.devices.errors import DeviceFault
    from rl_garden.training.online.entrypoints.rlpd import RLPDArgs
    from real_world_rl.deploy.checkpoint import DeployArgs, build_deploy_env

    robot = dict(FAKE_FRANKA)
    if device_step_limit:
        robot["limits"] = {**robot["limits"], "max_delta_per_step": {"joint_rad": 0.5}}
    connection = dict(robot=robot, home_joints=[0.0] * 7, reset_settle_s=0.0)
    trained = RealRobotEnvConfig(**connection, action_mode="joint_abs", limits=env_limits(joints=[[-1.0, 1.0]] * 7))
    training_args = RLPDArgs(num_envs=1, num_eval_envs=1, buffer_size=8, buffer_device="cpu")
    training_args.real_robot = trained
    args = DeployArgs(checkpoint="unused.pt", real_robot=RealRobotEnvConfig(**connection))

    env = build_deploy_env(args, training_args)
    try:
        if device_step_limit:
            env.reset()
        else:
            with pytest.raises(DeviceFault, match="max_delta_per_step"):
                env.reset()
    finally:
        env.close()


def test_deploy_main_reports_missing_joint_step_limit_as_device_error(_claim_dir, capsys):
    from rl_garden.training.online.entrypoints.rlpd import RLPDArgs
    from real_world_rl.deploy.checkpoint import DEVICE_ERROR_EXIT_CODE, DeployArgs, build_deploy_env, main

    connection = dict(robot=FAKE_FRANKA, home_joints=[0.0] * 7, reset_settle_s=0.0)
    training_args = RLPDArgs(num_envs=1, num_eval_envs=1, buffer_size=8, buffer_device="cpu")
    training_args.real_robot = RealRobotEnvConfig(
        **connection, action_mode="joint_abs", limits=env_limits(joints=[[-1.0, 1.0]] * 7)
    )
    args = DeployArgs(checkpoint="unused.pt", real_robot=RealRobotEnvConfig(**connection), episodes=1)
    env = build_deploy_env(args, training_args)

    class _UnusedPolicy:
        def eval(self):
            pass

    assert main(args, env=env, policy=_UnusedPolicy()) == DEVICE_ERROR_EXIT_CODE
    assert "max_delta_per_step" in capsys.readouterr().err


# -- arm layout: num_arms / arm_names, grippers last ------------------------------------------

_TWO_ARM_CART = dict(_CART, num_arms=2, arm_names=["left", "right"])


def test_layout_helpers_put_the_arm_blocks_first_and_one_gripper_per_arm_last():
    from real_world_rl.contracts.action import (
        action_dim_of,
        arm_block_slices,
        gripper_slice,
        num_grippers_of,
    )

    assert (action_dim_of(_CART), num_grippers_of(_CART)) == (7, 1)
    assert arm_block_slices(_CART) == [slice(0, 6)]
    assert gripper_slice(_CART) == slice(6, 7)
    assert (action_dim_of(_TWO_ARM_CART), num_grippers_of(_TWO_ARM_CART)) == (14, 2)
    assert arm_block_slices(_TWO_ARM_CART) == [slice(0, 6), slice(6, 12)]
    assert gripper_slice(_TWO_ARM_CART) == slice(12, 14)
    arm_only = dict(_TWO_ARM_CART, gripper_in_action=False)
    assert (action_dim_of(arm_only), num_grippers_of(arm_only)) == (12, 0)
    assert gripper_slice(arm_only) == slice(12, 12)


def test_env_num_grippers_reads_the_contract_and_defaults_to_one():
    from real_world_rl.contracts.action import env_num_grippers

    two_arms = _ContractEnv("cartesian_delta", 6)
    two_arms.action_contract.update(num_arms=2, arm_names=["left", "right"])
    assert env_num_grippers(two_arms) == 2
    assert env_num_grippers(_ContractEnv("cartesian_delta", 6)) == 1
    assert env_num_grippers(_ContractEnv("cartesian_delta", 6, gripper_in_action=False)) == 0
    assert env_num_grippers(gym.Env()) == 1  # contract-less: the legacy trailing gripper


def test_real_robot_env_contract_names_its_single_arm_and_sidecars_carry_it(tmp_path):
    from real_world_rl.contracts.action import write_contract_sidecar

    env = _real_env()
    contract = env.get_wrapper_attr("action_contract")
    assert (contract["num_arms"], contract["arm_names"]) == (1, ["arm"])
    demo_contract = demo_contract_of(env)
    assert (demo_contract["num_arms"], demo_contract["arm_names"]) == (1, ["arm"])
    _write_pkl(tmp_path / "a.pkl", action_dim=7)
    write_contract_sidecar(tmp_path / "a.pkl", demo_contract)
    saved = read_contract_sidecar(tmp_path / "a.pkl")
    assert (saved["num_arms"], saved["arm_names"]) == (1, ["arm"])


def test_sidecar_without_arm_layout_reads_as_one_arm_against_a_single_arm_env(tmp_path):
    _write_pkl(tmp_path / "a.pkl", action_dim=7, meta=_CART)
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        count = load_demo_pkls(
            [str(tmp_path / "*.pkl")], lambda *a, **k: None, "cpu",
            expected_contract=dict(_CART, num_arms=1, arm_names=["arm"]),
        )
    assert count == 2


@pytest.mark.parametrize(
    "recorded, field",
    [(_CART, "num_arms"), (dict(_TWO_ARM_CART, arm_names=["right", "left"]), "arm_names")],
)
def test_arm_layout_mismatch_raises_like_the_other_fields(tmp_path, recorded, field):
    _write_pkl(tmp_path / "a.pkl", action_dim=14, meta=recorded)
    with pytest.raises(ValueError) as error:
        load_demo_pkls([str(tmp_path / "*.pkl")], lambda *a, **k: None, "cpu", expected_contract=_TWO_ARM_CART)
    message = str(error.value)
    assert f"{field}: recorded=" in message and "num_arms=2" in message


def test_two_arm_action_width_is_checked_against_the_layout(tmp_path):
    _write_pkl(tmp_path / "a.pkl", action_dim=7, meta=_TWO_ARM_CART)
    with pytest.raises(ValueError, match="action dim 7.*expects 14"):
        load_demo_pkls([str(tmp_path / "*.pkl")], lambda *a, **k: None, "cpu", expected_contract=_TWO_ARM_CART)


def test_teleop_rejects_a_single_arm_source_on_a_two_arm_env():
    env = _ContractEnv("cartesian_delta", 6)
    env.action_contract.update(num_arms=2, arm_names=["left", "right"])
    with pytest.raises(ValueError, match="num_arms=2"):
        TeleopInterventionWrapper(env, teleop=_Teleop())
