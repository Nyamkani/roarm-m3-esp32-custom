"""Matches the local firmware's T232 serializer; synthetic, not hardware data."""
def reply(seq: int = 3, oldest: int = 1, newest: int = 3, frozen: bool = True,
          run: int = 1, actual: int = 2942) -> dict:
    timestamp = 1_000_000 + seq * 20000
    return {'T': 232, 'ok': True, 'count': newest-oldest+1, 'oldest_seq': oldest,
            'newest_seq': newest, 'run': run, 'frozen': frozen,
            'sample': {'seq': seq, 'timestamp_us': timestamp, 'operation': 2, 'phase': 9,
                       'stage': 0, 'servo_id': 14, 'final_goal': 2927, 'commanded_goal': 2927,
                       'command_valid': True, 'last_tx_goal': 2927, 'tx_status': 1,
                       'tx_valid': True, 'tx_timestamp_us': timestamp-1000,
                       'servo_goal_readback': None, 'present_position': actual,
                       'present_velocity': 0, 'present_current': 75, 'feedback_valid': True,
                       'feedback_timestamp_us': timestamp-5000, 'feedback_age_us': 5000,
                       'target_error': 2927-actual, 'tracking_error': 2927-actual,
                       'stable_count': 0, 'comm_state': 6, 'reason': 1 if frozen else 0,
                       'terminal': frozen and seq == newest}}


def empty() -> dict:
    return {'T': 232, 'ok': False, 'count': 0, 'oldest_seq': 0, 'newest_seq': 0,
            'run': 0, 'frozen': False, 'sample': None}
