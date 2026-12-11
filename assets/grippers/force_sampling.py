def force_update_due(state,hz,key):
    """Compute at 200/500 Hz, while the caller reapplies held torque every 500 Hz."""
    if hz not in (200.,500.):raise ValueError('Force computation Hz must be 200 or 500')
    budget=state.get('force_compute_budget',1.)+hz/500.
    refresh=budget>=1.-1e-12 or key!=state.get('force_cache_key')
    state['force_compute_budget']=max(0.,budget-1.) if refresh else budget
    return refresh


def force_debug_payload(side,forces,indices,torques):
    """Keep observational metadata independent of NumPy/PhysX buffer types."""
    return dict(side=str(side),forces_gripper_frame_n=[[float(v) for v in row] for row in forces],joint_indices=[int(i) for i in indices],torques_nm=[float(v) for v in torques],scope='Model J-transpose force command, not measured fingertip force')
