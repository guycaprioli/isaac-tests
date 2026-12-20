# Area 5: motion adapter contract (issue #74, review finding 5 / work package B2)

Branch `issue-74-adapters` from `fix/wrist-cam-tilt` 290c4cd, 2026-12-20. Offline only: mocked
clients and a dry-run `RealArm` over `FakeArm`; no GPU, no arm, no viam-server.

## The bugs (confirmed on 290c4cd)

| Adapter | Bug | Fix |
|---|---|---|
| `cell/arm_viam.py` `ViamArm.set_position` | relative: omitted fields took the current value, then the current pose was added again; z=-5 from [400, 20, 100, 180, 0, 10] gave [800, 40, 95, 360, 0, 20] | omitted relative fields are 0; target from `cell.arm.resolve_pose_target`, then `check_pose_args` on the resolved target |
| `cell/arm_mirror_viam.py` `_ViamShim.set_position` / `set_servo_angle` | same double add; no validation at all before `submit_*_move` | same helpers; pose and joint targets checked before submit |
| `ViamArm.set_position` | `MotionClient.move`'s return (viam-sdk 0.86.1: `response.success`) ignored, so False was code 0 | `result is False` gives `CODE_HAS_ERROR` and `last_error`; None (arm API) and True stay 0 |
| `_ViamShim.get_is_moving` | the future's exception was checked, its False result was not | a False result sets `error_code = CODE_HAS_ERROR`, which `MirrorArm._wait_controller` returns |
| `cell/arm_real.py` `RealArm.set_servo_angle` | relative calls checked a zero placeholder, so NaN reached `_send` | `check_joint_request` (shape, finiteness) before any read or send, then the current angles are read and the resolved target limit-checked |
| `RealArm.set_position` | relative calls range-checked the deltas as if absolute, never the target | finiteness on the deltas, then the resolved target through `check_pose_args`; the SDK still gets the relative request as asked |
| `ViamArm.set_servo_angle` | relative target not limit-checked; the angle read's code ignored | same as RealArm |

Shared helpers added to `cell/arm.py`: `resolve_pose_target`, `resolve_joint_target`,
`check_joint_request` (numpy scalars accepted, bool refused). Read failures or a current pose that
is not six finite numbers give `CODE_NOT_READY` (-2) and nothing is sent.

## Numbers

- Reviewer's cases folder (`python -m pytest -q docs/review-2026-12-19/verification/cases/`):
  before 18 failed, 8 passed; after **15 failed, 11 passed**. The three that turned green are
  `test_real_relative_joint_rejects_nonfinite`, `test_viam_relative_keeps_unspecified_axes`,
  `test_viam_false_move_response`; the other 15 belong to issues #71, #72 and #73 (sorting, grip
  routing, guarded descent). Log: `logs/adapter-contract-review-cases-after.log`.
- `docs/review-2026-12-19/test_review_v1.py`: before 18 failed, 8 passed; after 15 failed, 11
  passed (the same three cases). Both reviewer files are unchanged.
- `tests/test_arm_adapters_relative.py`: 28 cases, all pass (env_isaacsim and env_mujoco). The
  reviewer's three adapted, plus: relative with all six fields, relative with only yaw, absolute
  unchanged, None and True from move are success, non-finite refused before the pose read,
  limit violation after resolving (ViamArm x+700 from 400 gives `CODE_TCP_LIMIT`; RealArm joint 1
  +300 from 100 gives `CODE_JOINT_LIMIT` with only `get_servo_angle` in the call log; RealArm z+200
  from 1200 gives `CODE_TCP_LIMIT`), inf, None, short lists and servo 9 on RealArm relative, the
  mirror shim's relative pose and joint maths, its refusals before submit, False from the move
  future on the mirror path, None/True there, and an exception there.
- Full suite (`~/env_isaacsim/bin/python -m pytest -q tests/`): 903 passed, 2 skipped.

## Optional routes

Motion through Viam has run only against the Docker controller simulator. It stays opt-in: nothing
in `cell` selects `ViamArm` or `ViamMirrorArm`, only scripts that construct one by name; the
`ViamArm` module docstring now says so, and that live obstacles stay off by default. No route was
newly switched off: a gate on relative moves would have made the reviewer's mocked case pass only
because a `Mock` attribute is truthy, and relative moves have no caller. The camera/data role of
Viam needs none of this. Contract paragraph: docs/sdk-vs-viam.md "Adapter contract".

## Hand-over

Done: the three adapters resolve relative requests with omitted fields as zero, refuse non-finite
or malformed input before reading or sending, validate the resolved absolute target before
dispatch, and treat an explicit False from the motion service as a failure on both Viam paths;
28 new offline cases, the reviewer's three motion-adapter cases green (cases folder 18/8 to 15/11),
full suite 903 passed. Not done: nothing here ran against a controller (the Docker simulator or a
real 850); `cell/arm_mirror.py`'s own `check_pose_args` on raw relative deltas is untouched (out
of scope, its shim now checks the resolved target); the other 15 reviewer cases are #71 to #73.
Next step: when Viam motion is considered for the real arm, run one relative move per adapter on
the Docker simulator under the controller lock and compare the landed pose with the target.
