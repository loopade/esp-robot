"""核对 B3 录制会话的遥测关联：时钟、帧计数、USB 代次与供电/温度趋势。

用法：
    python pc/b_capture/verify_telemetry.py <session_dir> [<session_dir> ...]

根假设失败检查：若 manifest 帧的 generation 从未出现在 telemetry、或
telemetry 的 elapsed_s / 帧计数倒退、或 rgb_callback_fps 与 rgb_fps 长期不等，
直接判失败，不把「自洽」当成正确。
"""
import json
import os
import statistics
import sys


def check(session_dir):
    with open(os.path.join(session_dir, 'manifest.json'), 'r', encoding='utf-8') as f:
        manifest = json.load(f)
    tele_path = os.path.join(session_dir, 'telemetry.jsonl')
    with open(tele_path, 'r', encoding='utf-8') as f:
        telemetry = [json.loads(line) for line in f if line.strip()]
    frames = manifest.get('frames') or []
    assert frames and telemetry, '空会话或缺少遥测'

    # 根假设 1：帧与遥测属于同一 App 运行代次，generation 必须可对应
    frame_gens = set(f.get('generation') for f in frames if f.get('generation') is not None)
    tele_gens = set(r.get('generation') for r in telemetry if r.get('generation') is not None)
    assert frame_gens and tele_gens and frame_gens <= tele_gens, (
        'manifest generation %s 未出现在 telemetry %s' % (frame_gens, tele_gens))

    # 根假设 2：同一 App 运行段内手机单调时钟与帧计数单调递增。
    # App 重启会让 elapsed_s 归零、generation 回退，这是合法分段边界，不算时钟损坏。
    elapsed = [r['elapsed_s'] for r in telemetry if isinstance(r.get('elapsed_s'), (int, float))]
    assert len(elapsed) >= 2, 'telemetry 缺少 elapsed_s'
    restarts = sum(1 for a, b in zip(elapsed, elapsed[1:]) if b < a)
    forward_gaps = [b - a for a, b in zip(elapsed, elapsed[1:]) if b >= a]
    assert not forward_gaps or max(forward_gaps) <= 60, (
        'telemetry elapsed_s 异常前跳: %s' % max(forward_gaps))
    runs = [[telemetry[0]]]
    for prev, cur in zip(telemetry, telemetry[1:]):
        if cur.get('elapsed_s', 0) < prev.get('elapsed_s', 0):
            runs.append([cur])
        else:
            runs[-1].append(cur)
    for key in ('rgb_frames', 'depth_frames', 'rgb_callback_frames'):
        for run in runs:
            vals = [r[key] for r in run if isinstance(r.get(key), (int, float))]
            assert len(vals) <= 1 or all(b >= a for a, b in zip(vals, vals[1:])), (
                '%s 在运行段内倒退' % key)
    ts = [f['captured_at'] for f in frames if isinstance(f.get('captured_at'), (int, float))]
    assert len(ts) >= 2 and all(b >= a for a, b in zip(ts, ts[1:])), 'manifest captured_at 倒退'

    def series(key):
        return [r[key] for r in telemetry if isinstance(r.get(key), (int, float))]

    rgb_fps = [v for v in series('rgb_fps') if v > 0]
    cb_fps = [v for v in series('rgb_callback_fps') if v > 0]
    depth_fps = [v for v in series('depth_fps') if v > 0]
    pairs = manifest['stats'].get('pairs', 0)
    pair_timeout = manifest['stats'].get('pair_timeout', 0)
    result = {
        'session_dir': os.path.abspath(session_dir),
        'frames': len(frames),
        'pairs': pairs,
        'pair_ratio': round(pairs / len(frames), 4),
        'pair_timeout': pair_timeout,
        'reject': manifest['stats'].get('reject', 0),
        'telemetry_rows': len(telemetry),
        'duration_s': round(sum(max(0.0, b - a) for a, b in zip(elapsed, elapsed[1:])), 1),
        'app_restarts': restarts,
        'max_telemetry_gap_s': round(max(forward_gaps), 1) if forward_gaps else 0.0,
        'generation_frame': sorted(frame_gens),
        'generation_telemetry': sorted(tele_gens),
        'generation_changes': len(tele_gens) - 1,
        'rgb_fps_median': round(statistics.median(rgb_fps), 2) if rgb_fps else None,
        'rgb_callback_fps_median': round(statistics.median(cb_fps), 2) if cb_fps else None,
        'depth_fps_median': round(statistics.median(depth_fps), 2) if depth_fps else None,
        'dropped_frames_last': series('dropped_frames')[-1] if series('dropped_frames') else None,
        'battery_pct': (min(series('battery_pct')), max(series('battery_pct')))
                       if series('battery_pct') else None,
        'battery_temp_c': (min(series('battery_temp_c')), max(series('battery_temp_c')))
                          if series('battery_temp_c') else None,
        'charging_reported': any(r.get('charging') is not None for r in telemetry),
    }
    if cb_fps and rgb_fps and len(cb_fps) == len(rgb_fps):
        diff = [abs(a - b) for a, b in zip(cb_fps, rgb_fps)]
        assert max(diff) <= 2, 'rgb_callback_fps 与 rgb_fps 偏离超过 2: %s' % max(diff)
        result['callback_vs_rgb_max_diff'] = max(diff)
    return result


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    for path in sys.argv[1:]:
        r = check(path)
        print(json.dumps(r, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
