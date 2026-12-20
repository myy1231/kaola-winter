"""Offline-only empty-gripper withdrawal after the existing guarded release."""

import numpy as np


def continuous_retreat(kin, release, stack, place_tilt_deg, offset_mm):
    """Keep touchdown F5 and shift the open TCP toward the fixed finger during ascent.

    The closed grasp and the opening pose stay unchanged. The direction comes from
    the tool, not the simulated block. Offset zero isolates the effect of holding F5.
    """
    q0 = release.q_deg
    pose = kin.forward_tcp(q0)
    start = pose[:3, 3]
    axis = pose[:2, 0]
    norm = np.linalg.norm(axis)
    height = release.stack_top_z_mm + stack["retreat_clearance_mm"] - start[2]
    if not (np.isfinite(offset_mm) and offset_mm >= 0 and norm > 1e-6 and height > 7.):
        raise ValueError("Invalid retreat geometry")
    shift = axis * (offset_mm / norm)
    for final_tilt in dict.fromkeys((place_tilt_deg, *stack["hover_tilt_candidates_deg"], 30., 35., 40.)):
        prev = q0
        path = []
        try:
            # Reuse the release planner's height and tilt schedule, with no square-yaw search.
            for dz in np.r_[3., np.linspace(7., height, 12)]:
                blend = np.clip((dz-3.) / 29., 0., 1.)
                tilt = place_tilt_deg + blend * (final_tilt - place_tilt_deg)
                target = start + np.r_[shift * min(1., dz/7.), dz]
                q = kin.topdown_ik(target, tilt, None, seed=prev)
                # None penalizes roll drift, but the fit is soft. Recheck the exact hold.
                q[4] = q0[4]
                actual = kin.forward_tcp(q)[:3, 3]
                if (np.linalg.norm(actual-target) > kin.position_tol_mm
                        or actual[2] <= kin.forward_tcp(prev)[2, 3]):
                    raise ValueError("Withdrawal did not maintain the rising TCP path")
                kin.check_empty_retreat_step(prev, q, release.stack_xy_mm, release.stack_yaw_deg,
                                             release.extraction_floor_z_mm, max_step_deg=max(abs(q-prev)))
                path.append(q)
                prev = q
            kin.check_empty_retreat_step(prev, release.home_deg, release.stack_xy_mm,
                                         release.stack_yaw_deg, release.stack_top_z_mm,
                                         max_step_deg=max(abs(release.home_deg-prev)))
        except ValueError:
            continue
        return tuple(path)
    raise ValueError("No guarded continuous withdrawal and return-home path")
