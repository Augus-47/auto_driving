"""Reject wrong-clock measurements before they can poison filter timestamp history."""


def clock_problem(stamp_ns, now_ns, simulated, future_tolerance_ns):
    if stamp_ns <= 0:
        return 'invalid_stamp'
    if simulated and now_ns <= 0:
        return 'waiting_for_clock'
    if now_ns > 0 and stamp_ns-now_ns > future_tolerance_ns:
        return 'future_stamp'
    return None
