"""ROS-independent, serialized trajectory controller shared by mock and real backends.

All public joint vectors use the SDK's motor coordinates (radians). Model joint
signs are applied only by ArmModel, including the separate /joint_states output.
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np
from scipy.interpolate import BPoly, PPoly


class MotionError(RuntimeError):
    pass


HOME_POSITION_TOLERANCE_RAD = .04


def vector(values, count, label):
    result = np.asarray(values, dtype=float)
    if result.shape != (count,) or not np.all(np.isfinite(result)):
        raise ValueError(f"{label}: 需要 {count} 个有限值 / Expected {count} finite values")
    return result.copy()


def extrema(poly, derivative=0):
    """Analytic per-axis extrema for one polynomial segment, including endpoints.

    计算单段多项式每个轴的解析极值，包括首尾点。
    """
    values = poly.derivative(derivative).c[:, 0, :]
    span = float(poly.x[-1] - poly.x[0])
    bounds = []
    for coefficients in values.T:
        roots = np.roots(np.polyder(coefficients))
        points = [0., span] + [float(root.real) for root in roots
                               if abs(root.imag) < 1e-8 and 0. < root.real < span]
        samples = np.polyval(coefficients, points)
        bounds.append((min(samples), max(samples)))
    return np.asarray(bounds).T


class Plan:
    """Piecewise quintics; validates derivatives and curved-path collision samples.

    分段五次多项式，验证导数和曲线上的碰撞采样点。
    """

    def __init__(self, model, start_q, start_v, points, canceled=lambda: False):
        self.parts = []
        self.duration = 0.
        q, v = start_q.copy(), start_v.copy()
        a = np.zeros(model.count)
        for point in points:
            if canceled():
                raise MotionError("规划被停止或其他控制请求取消。 / Planning canceled by a stop or another control request.")
            end = float(point["time_from_start"])
            if not math.isfinite(end) or end <= self.duration:
                raise ValueError("轨迹时间必须为正且严格递增。 / Trajectory times must be positive and strictly increasing.")
            if end > 300.:
                raise ValueError("单个目标限时 300 秒。 / One goal is limited to 300 seconds.")
            target = vector(point["positions"], model.count, "positions")
            target_v = vector(point.get("velocities", np.zeros(model.count)), model.count, "velocities")
            target_a = vector(point.get("accelerations", np.zeros(model.count)), model.count, "accelerations")
            model.validate(target)
            span = end - self.duration
            poly = PPoly.from_bernstein_basis(BPoly.from_derivatives(
                [0., span], [[q, v, a], [target, target_v, target_a]],
            ))
            low, high = extrema(poly)
            if np.any(low < model.lower - 1e-8) or np.any(high > model.upper + 1e-8):
                raise MotionError("插值轨迹超出关节限位。 / Interpolated trajectory exceeds joint limits.")
            vl, vh = extrema(poly, 1)
            al, ah = extrema(poly, 2)
            peak_v = np.maximum(abs(vl), abs(vh))
            peak_a = np.maximum(abs(al), abs(ah))
            if np.any(peak_v > model.velocity + 1e-6):
                raise MotionError("轨迹超出关节速度限制，请延长时长。 / Trajectory exceeds joint velocity limits. Increase duration.")
            if np.any(peak_a > model.acceleration + 1e-6):
                raise MotionError("轨迹超出关节加速度限制，请延长时长。 / Trajectory exceeds joint acceleration limits. Increase duration.")
            steps = max(1, int(np.ceil(span / .05)), int(np.ceil(max(peak_v) * span / .0125)))
            if steps > 12000:
                raise MotionError("轨迹段需要过多的碰撞采样点。 / Trajectory segment needs too many collision samples.")
            previous = q.copy()
            for sample in np.linspace(0., span, steps + 1):
                if canceled():
                    raise MotionError("规划被停止或其他控制请求取消。 / Planning canceled by a stop or another control request.")
                current = poly(sample)
                hit = model.collision(previous, current)
                if hit is not None:
                    raise MotionError(f"轨迹碰撞 / Trajectory collision: {hit['pair']}")
                previous = current
            self.parts.append((self.duration, end, poly))
            self.duration = end
            q, v, a = target, target_v, target_a
        if not self.parts:
            raise ValueError("轨迹必须至少包含一个点。 / Trajectory must contain at least one point.")
        if max(abs(v)) > 1e-8 or max(abs(a)) > 1e-8:
            raise ValueError("末端时刻的速度和加速度必须为零。 / Final velocity and acceleration must be zero.")
        self.target = q.copy()

    def sample(self, elapsed):
        elapsed = float(np.clip(elapsed, 0., self.duration))
        for start, end, poly in self.parts:
            if elapsed <= end:
                t = elapsed - start
                return poly(t), poly(t, 1), poly(t, 2)
        raise AssertionError("轨迹时间超出计划范围。 / Trajectory time outside the plan.")


class Engine:
    """One command owner. Motion is never sent by subscriber or action threads.

    仅由控制线程发送运动指令；订阅线程和动作线程均不发指令。
    """

    def __init__(self, model, backend, sample_period=.02, enabled=False):
        self.model, self.backend = model, backend
        self.sample_period = float(sample_period)
        self._lock = threading.RLock()
        self._enabled = bool(enabled)
        self._active = None
        self._results = {}
        self._home_status = {}
        self._next_id = 0
        self._mode = "idle" if enabled else "disabled"
        self._last_error = ""
        self._collision_blocked = False
        self._tracking_since = None
        self._hold = None
        self._last_tick = None
        self._stopped = False
        self._ik_adapters = {}
        self._ik_solvers = {}
        self._planning = False
        self._epoch = 0
        q, _, _ = self.state()
        self.model.validate(q)
        hit = self.model.collision(q, q)
        if hit is not None:
            self.backend.brake()
            raise MotionError(f"初始姿态与碰撞几何相交 / Initial configuration intersects collision geometry: {hit['pair']}")

    @property
    def status(self):
        with self._lock:
            return dict(enabled=self._enabled, mode=self._mode,
                        active_id=self._active["id"] if self._active else None,
                        last_error=self._last_error,
                        collision_blocked=self._collision_blocked, **self._home_status)

    def state(self):
        with self._lock:
            q, v, effort = self.backend.read()
            return tuple(vector(x, self.model.count, label) for x, label in
                         ((q, "position feedback"), (v, "velocity feedback"), (effort, "effort feedback")))

    def result(self, token):
        with self._lock:
            result = self._results.get(token)
            return dict(result) if result is not None else None

    def _joint_error_detail(self, target, actual):
        index = int(np.argmax(np.abs(target - actual)))
        return (f"{self.model.names[index]}: target={target[index]:+.3f} rad, "
                f"actual={actual[index]:+.3f} rad, error={abs(target[index] - actual[index]):.3f} rad")

    def _record_home_feedback(self, q, v, phase):
        self._home_status.update(
            home_phase=phase,
            home_max_error_rad=f"{max(abs(q)):.5f}",
            home_max_speed_rad_s=f"{max(abs(v)):.5f}",
            home_joint_feedback="; ".join(
                f"{name}: target=0, actual={position:+.5f} rad, error={abs(position):.5f} rad, v={velocity:+.5f} rad/s"
                for name, position, velocity in zip(self.model.names, q, v)),
        )

    def _finish(self, success, error="", canceled=False):
        if self._active is not None:
            token = self._active["id"]
            if token == self._home_status.get("home_id"):
                phase = "complete" if success else ("canceled" if canceled else "failed")
                if not success:
                    self._home_status["home_end_phase"] = self._home_status["home_phase"]
                self._home_status.update(home_phase=phase, home_error=error)
            self._results[token] = dict(success=success, error=error, canceled=canceled)
            if len(self._results) > 200:
                del self._results[min(self._results)]
        self._active = None
        self._tracking_since = None

    def _ordered(self, names, points):
        names = tuple(names)
        if len(names) != self.model.count or len(set(names)) != len(names) or set(names) != set(self.model.names):
            raise ValueError("关节名必须逐一包含所选电机关节，且不能重复。 / joint names must contain every selected motor joint exactly once")
        order = [names.index(name) for name in self.model.names]
        if not points or len(points) > 2000:
            raise ValueError("轨迹点数量必须在 1 到 2000 之间。 / Expected 1 to 2000 trajectory points.")
        result = []
        for point in points:
            row = dict(point)
            for key in ("positions", "velocities", "accelerations"):
                if key in row:
                    row[key] = vector(row[key], self.model.count, key)[order]
            result.append(row)
        # ROS trajectories may include an explicit current-state point at time 0. / ROS 轨迹可以包含显式指定的零时刻当前状态点。
        if float(result[0]["time_from_start"]) == 0.:
            current = self.state()[0]
            if max(abs(result[0]["positions"] - current)) > .02:
                raise ValueError("零时刻轨迹点必须与当前反馈一致。 / Time-zero point must match current feedback.")
            result = result[1:]
        return result

    def submit_trajectory(self, names, points, *, homing=False):
        with self._lock:
            if not self._enabled:
                raise MotionError("控制未使能，请先调用 /t701_ht/set_enabled。 / Control is disabled. Call /t701_ht/set_enabled first.")
            if self._active is not None or self._planning:
                raise MotionError("有另一条轨迹正在执行，请取消或等待完成。 / Another trajectory is active. Cancel it or wait for completion.")
            q, v, _ = self.state()
            self.model.validate(q)
            ordered = self._ordered(names, points)
            self._planning = True
            epoch = self._epoch
        try:
            # Geometry preprocessing may take seconds. The command owner remains
            # free to hold/brake, and stop invalidates this pending plan immediately.
            # 几何预处理可能耗时数秒。控制线程仍可保持或刹车；停止会立即使待完成的规划失效。
            plan = Plan(self.model, q, v, ordered, canceled=lambda: self._epoch != epoch)
        except BaseException:
            with self._lock:
                if self._epoch == epoch:
                    self._planning = False
            raise
        with self._lock:
            if self._epoch != epoch or not self._enabled:
                raise MotionError("规划期间控制状态已变化，未发送目标。 / Control changed while planning. Goal not sent.")
            self._planning = False
            actual = self.state()[0]
            if max(abs(actual - q)) > .02:
                raise MotionError("规划期间机械臂已移动，请根据当前反馈重新提交。 / Arm moved while planning. Resubmit from current feedback.")
            if homing:
                for side in self.model.sides:
                    self.backend.gripper(side, 0.)
            self._next_id += 1
            self._active = dict(id=self._next_id, plan=plan, start=time.monotonic())
            self._mode = "homing" if homing else "trajectory"
            if homing:
                self._home_status = dict(home_id=self._next_id, home_plan_s=f"{plan.duration:.2f}")
                self._record_home_feedback(actual, v, "arm_return")
            self._last_error = ""
            self._collision_blocked = False
            self._tracking_since = None
            self._stopped = False
            return self._next_id

    def submit_target(self, names, positions, duration=3.):
        duration = float(duration)
        if not math.isfinite(duration) or duration <= 0.:
            raise ValueError("时长必须为正数。 / Duration must be positive.")
        return self.submit_trajectory(names, [dict(time_from_start=duration, positions=positions)])

    def submit_pose(self, side, transform):
        """Cartesian targets use the unchanged Python SDK 2.0 OSQP solver.

        笛卡尔目标沿用 Python SDK 2.0 的 OSQP 求解器。
        """
        with self._lock:
            if not self._enabled or self._active is not None or self._planning:
                raise MotionError("请先使能控制并完成正在执行的运动。 / Enable control and finish the active motion first.")
            if side not in self.model.sides:
                raise ValueError("目标侧未被选中。 / Target side is not selected.")
            target = np.asarray(transform, dtype=float)
            if target.shape != (4, 4) or not np.all(np.isfinite(target)):
                raise ValueError("需要 base_link 坐标系下的有限 4×4 位姿矩阵。 / Expected a finite 4x4 pose in base_link.")
            if (not np.allclose(target[3], [0., 0., 0., 1.]) or
                    not np.allclose(target[:3, :3].T @ target[:3, :3], np.eye(3), atol=1e-5) or
                    not np.isclose(np.linalg.det(target[:3, :3]), 1., atol=1e-5)):
                raise ValueError("无效的刚体变换。 / Invalid rigid transform.")
            from .qp_adapter import ArmQPAdapter
            from .qp_ik import PinocchioOSQPIK
            q, _, _ = self.state()
            adapter = self._ik_adapters.get(side)
            if adapter is None:
                adapter = ArmQPAdapter(self.model, side)
                self._ik_adapters[side] = adapter
                self._ik_solvers[side] = PinocchioOSQPIK(
                    adapter, max_joint_velocity=.5, max_joint_acceleration=2.,
                    max_linear_velocity=.10, max_angular_velocity=.5,
                    singularity_threshold=.02, singularity_damping=.01,
                )
            adapter.set_context(q)
            solver = self._ik_solvers[side]
            index = self.model.sides.index(side) * 7
            solver.reset(posture_reference=q[index:index + 7])
            self._next_id += 1
            self._active = dict(id=self._next_id, kind="qp_ik", side=side,
                                target=target.copy(), command=q.copy(), start=time.monotonic())
            self._mode = "qp_ik"
            self._last_error = ""
            self._collision_blocked = False
            self._tracking_since = None
            self._stopped = False
            return self._next_id

    def _tick_ik(self, active, actual, now):
        side = active["side"]
        index = self.model.sides.index(side) * 7
        adapter, solver = self._ik_adapters[side], self._ik_solvers[side]
        adapter.set_context(actual)
        command = active["command"].copy()
        try:
            result = solver.step(command[index:index + 7], active["target"], self.sample_period)
        except Exception as error:
            solver.reset()
            self._finish(False, str(error))
            self._last_error = str(error)
            self._mode = "ik_hold"
            self._hold = actual.copy()
            self.backend.command(actual, np.zeros(self.model.count))
            return
        command[index:index + 7] = result.joint_position
        velocity = np.zeros(self.model.count)
        velocity[index:index + 7] = result.joint_velocity
        hit = self.model.collision(actual, command)
        if hit is None:
            hit = self.model.collision(command, command + .10 * velocity)
        if hit is not None:
            solver.reset()
            self._collision_blocked = True
            self._finish(False, f"QP 逆解碰撞 / QP IK collision: {hit['pair']}")
            self._mode = "collision_hold"
            self._hold = actual.copy()
            self.backend.command(actual, np.zeros(self.model.count))
            return
        if max(abs(command - actual)) > .35:
            raise MotionError("QP 逆解跟踪误差超过 0.35 rad。 / QP IK tracking error exceeds 0.35 rad.")
        self.backend.command(command, velocity)
        active["command"] = command
        measured = self.model.forward(actual)[side]
        from scipy.spatial.transform import Rotation
        measured_position_error = np.linalg.norm(active["target"][:3, 3] - measured[:3, 3])
        measured_rotation_error = Rotation.from_matrix(active["target"][:3, :3] @ measured[:3, :3].T).magnitude()
        measured_velocity = self.state()[1]
        if (result.position_error < .002 and result.rotation_error < .03 and
                measured_position_error < .002 and measured_rotation_error < .03 and
                max(abs(command - actual)) < .03 and max(abs(measured_velocity)) < .08 and
                max(abs(result.joint_velocity)) < .03):
            self._hold = command.copy()
            self._finish(True)
            self._mode = "idle"
        elif now - active["start"] > 20.:
            self._hold = actual.copy()
            detail = (f"未到达 QP 逆解目标 / QP IK target was not reached: "
                      f"measured={1000 * measured_position_error:.1f} mm, {np.degrees(measured_rotation_error):.2f} deg; "
                      f"solver={1000 * result.position_error:.1f} mm, {np.degrees(result.rotation_error):.2f} deg; "
                      f"max joint error {self._joint_error_detail(command, actual)}")
            self._finish(False, detail)
            self._last_error = detail
            self._mode = "ik_hold"

    def _start_home(self):
        q, v, _ = self.state()
        self.model.validate(q)
        distance = abs(q)
        duration = max(3., float(np.max(1.875 * distance / np.minimum(self.model.velocity, .3))),
                       float(np.sqrt(np.max(6. * distance / self.model.acceleration))))
        return self.submit_trajectory(self.model.names, [dict(
            time_from_start=duration, positions=np.zeros(self.model.count))], homing=True)

    def home(self):
        with self._lock:
            if not self._enabled or self._mode == "fault":
                raise MotionError("确认驱动正常并使能后再请求回零。 / Enable healthy control before requesting home.")
            # The prior QP/trajectory endpoint can differ from measured arrival.
            # Keep the measured start while the return path is planned, rather
            # than letting an idle tick continue toward that old endpoint.
            # 上一条 QP 或轨迹终点可能不同于实测位置。规划回零期间保持实测起点，
            # 避免空闲控制周期继续追踪上一终点。
            q, _, _ = self.state()
            self.model.validate(q)
            if not self._enabled:
                raise MotionError("回零规划开始前控制已停止。 / Control stopped before home planning.")
            self._hold = q.copy()
            self._epoch += 1
            self._planning = False
            self._finish(False, "已由回零请求替代。 / Replaced by a return-to-zero request.", canceled=True)
        try:
            return self._start_home()
        except Exception as exc:
            with self._lock:
                self._emergency(str(exc))
            raise

    def cancel(self, token, return_home=True):
        with self._lock:
            if self._active is None or self._active["id"] != token:
                return False
            self._finish(False, "已取消，正在回零。 / Canceled. Returning to zero." if return_home else "已取消。 / Canceled.", canceled=True)
        if return_home:
            try:
                self.home()
            except Exception as exc:
                with self._lock:
                    self._emergency(str(exc))
        else:
            self.stop()
        return True

    def _emergency(self, reason):
        self._epoch += 1
        self._planning = False
        self._finish(False, reason)
        self._last_error = reason
        self._enabled = False
        self._mode = "fault"
        self._hold = None
        self.backend.brake()
        self._stopped = True

    def stop(self):
        with self._lock:
            self._epoch += 1
            self._planning = False
            self._finish(False, "紧急阻尼刹车 / Emergency damping brake", canceled=True)
            self._enabled = False
            self._mode = "braked"
            self._hold = None
            self.backend.brake()
            self._stopped = True

    def set_enabled(self, enabled):
        with self._lock:
            if not enabled:
                self.stop()
                return
            if self._active is not None or self._planning:
                raise MotionError("轨迹执行期间无法切换使能状态。 / Cannot change the enable state during an active trajectory.")
            q, _, _ = self.state()
            self.model.validate(q)
            hit = self.model.collision(q, q)
            if hit is not None:
                raise MotionError(f"当前姿态碰撞 / Current configuration collision: {hit['pair']}")
            self._enabled = True
            self._mode = "idle"
            self._last_error = ""
            self._collision_blocked = False
            self._hold = q.copy()
            self._last_tick = None
            self._stopped = False

    def gripper(self, side, value):
        with self._lock:
            if not self._enabled:
                raise MotionError("控制未使能。 / Control is disabled.")
            if self._mode in ("homing", "gripper_homing"):
                raise MotionError("回零期间不接收夹爪目标。 / Gripper goals are disabled during return to zero.")
            self.state()  # do not send on invalid/stale feedback / 反馈无效或过期时不发送指令。
            self.backend.gripper(side, value)

    def tick(self, now=None):
        with self._lock:
            now = time.monotonic() if now is None else float(now)
            try:
                q, v, _ = self.state()
                self.model.validate(q)
                if not self._enabled:
                    return
                if self._last_tick is not None and now - self._last_tick > .5:
                    raise MotionError("控制循环停滞超过 0.5 秒。 / Controller cycle stalled for over 0.5 seconds.")
                self._last_tick = now
                if self._active is None:
                    target = q.copy() if self._hold is None else self._hold
                    hit = self.model.collision(q, target)
                    if hit is not None:
                        raise MotionError(f"保持路径碰撞 / Hold path collision: {hit['pair']}")
                    self.backend.command(target, np.zeros(self.model.count))
                    self._hold = target.copy()
                    return
                active = self._active
                if active.get("kind") == "gripper_home":
                    target = active["target"]
                    self._record_home_feedback(q, v, "gripper_return")
                    hit = self.model.collision(q, target)
                    if hit is not None:
                        raise MotionError(f"回零保持时检测到碰撞 / Home hold collision: {hit['pair']}")
                    self.backend.command(target, np.zeros(self.model.count))
                    arm_settled = max(abs(q)) <= HOME_POSITION_TOLERANCE_RAD and max(abs(v)) <= .08
                    if getattr(self.backend, "grippers_settled", lambda: True)() and arm_settled:
                        self._record_home_gripper_feedback()
                        self._home_status["home_phase"] = "brake_send"
                        self.backend.brake()
                        self._enabled = False
                        self._stopped = True
                        self._hold = None
                        self._mode = "braked"
                        self._finish(True)
                    elif now > active["deadline"]:
                        self._record_home_gripper_feedback()
                        if not arm_settled:
                            raise MotionError("夹爪回零期间机械臂未能保持零位 / Arm left zero during gripper homing: "
                                              f"{self._joint_error_detail(target, q)}; max speed={max(abs(v)):.5f} rad/s")
                        raise MotionError("夹爪回零后未在 6 秒内稳定 / Gripper home did not settle within 6 seconds: "
                                          f"{self._home_status.get('home_gripper_feedback', 'no gripper feedback available')}")
                    elif now >= active.get("next_feedback", 0.):
                        self._record_home_gripper_feedback()
                        active["next_feedback"] = now + .5
                    return
                if active.get("kind") == "qp_ik":
                    self._tick_ik(active, q, now)
                    return
                plan = active["plan"]
                elapsed = now - active["start"]
                homing = self._mode == "homing"
                if homing:
                    self._record_home_feedback(q, v, "arm_settle" if elapsed >= plan.duration else "arm_return")
                desired, velocity, acceleration = plan.sample(elapsed)
                hit = self.model.collision(q, desired)
                future, _, _ = plan.sample(min(elapsed + .10, plan.duration))
                if hit is None:
                    hit = self.model.collision(desired, future)
                if hit is not None:
                    self._collision_blocked = True
                    self._finish(False, f"碰撞阻止运动 / Motion blocked by collision: {hit['pair']}")
                    self._last_error = f"碰撞 / Collision: {hit['pair']}"
                    self._mode = "collision_hold"
                    self._hold = q.copy()
                    self.backend.command(q, np.zeros(self.model.count))
                    return
                error = max(abs(desired - q))
                if error > .8:
                    raise MotionError(f"跟踪误差超出 0.8 rad / Tracking error exceeds 0.8 rad: {error:.3f} rad")
                if error > .35:
                    self._tracking_since = self._tracking_since or now
                    if now - self._tracking_since > .5:
                        raise MotionError(f"持续跟踪误差 / Persistent tracking error: {error:.3f} rad")
                else:
                    self._tracking_since = None
                self.backend.command(desired, velocity)
                if elapsed >= plan.duration:
                    position_tolerance = HOME_POSITION_TOLERANCE_RAD if homing else .03
                    if max(abs(q - plan.target)) <= position_tolerance and max(abs(v)) <= .08:
                        self._hold = plan.target.copy()
                        completed_token = active["id"]
                        if homing:
                            self._active = dict(id=completed_token, kind="gripper_home", target=plan.target.copy(), deadline=now + 6.)
                            self._mode = "gripper_homing"
                        else:
                            self._finish(True)
                            self._mode = "idle"
                    elif elapsed > plan.duration + 10.:
                        if homing:
                            raise MotionError("机械臂回零后未在 10 秒内稳定 / Arm home did not settle within 10 seconds: "
                                              f"{self._joint_error_detail(plan.target, q)}; max speed={max(abs(v)):.5f} rad/s; "
                                              f"limits={position_tolerance:.3f} rad, 0.080 rad/s")
                        raise MotionError(f"轨迹末端未在 10 秒内稳定 / Trajectory did not settle within 10 seconds: "
                                          f"{self._joint_error_detail(plan.target, q)}; "
                                          f"max measured speed={max(abs(v)):.3f} rad/s")
            except Exception as exc:
                self._emergency(str(exc))

    def _record_home_gripper_feedback(self):
        feedback = getattr(self.backend, "gripper_feedback", None)
        if feedback is not None:
            self._home_status["home_gripper_feedback"] = "; ".join(
                f"{side}: target=0, actual={position:+.5f} rad, error={abs(position):.5f} rad, v={velocity:+.5f} rad/s"
                for side, (position, velocity) in feedback().items())

    def shutdown(self, return_home=True):
        """Orderly SIGINT/SIGTERM returns home; fault/explicit stop never auto-restarts.

        有序处理 SIGINT/SIGTERM 时回零；故障或显式停止后不自动重启。
        """
        try:
            with self._lock:
                should_home = return_home and self._enabled and not self._stopped and self._mode != "fault"
            token = self.home() if should_home else None
            if token is not None:
                deadline = time.monotonic() + 40.
                while (self.result(token) is None or self._mode == "gripper_homing") and time.monotonic() < deadline:
                    self.tick()
                    time.sleep(self.sample_period)
        finally:
            self.stop()
            self.backend.close()
