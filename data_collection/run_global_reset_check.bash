#!/bin/bash
# 全域リセットの確かめ（2026/11/25〜）：正常に走っているときに MCL の全域リセットを呼び、集まり直すかを測る。
# VLM のきっかけで /global_localization を呼ぶ方針（ai_token_program/docs/notes.md 2026/11/25）の前提を確かめるためのもの。
# 中身は run_all_conditions.bash を mode=global_reset・config/collection_global.yaml で呼ぶだけ。
#
# 使い方（ワークスペースを source してから）:
#   ./run_global_reset_check.bash        # 本番（emcl2、collection_global.yaml の episodes 数、既定 10）
#   ./run_global_reset_check.bash 1      # 試し（1 エピソード）
#   LOCALIZERS="emcl2 amcl" ./run_global_reset_check.bash   # amcl（/reinitialize_global_localization）も
#
# 1 エピソード：保存しない走行 6 秒 → 記録 10 秒 → 全域リセットを呼ぶ → 60 秒記録
# 保存先：dataset/<日付>_global/emcl2_global_reset/ep_XXX/（画像・metadata.csv は他のデータセットと同じ形）
# 終わったら、エピソードごとの誤差と「回復」（2026_1029 と同じ定義）を表で表示する。

set -u

HERE=$(cd "$(dirname "$0")" && pwd)
EPISODES=${1:-}

if ! ros2 pkg prefix vlm_kidnapping_detect > /dev/null 2>&1; then
    echo "vlm_kidnapping_detect が見つかりません。ワークスペースの install/setup.bash を source してください" >&2
    exit 1
fi
export CONFIG="${HERE}/config/collection_global.yaml"
export LOCALIZERS=${LOCALIZERS:-emcl2}
export MODES=global_reset
export DATE=${DATE:-$(date +%Y_%m%d)_global}

echo "設定: localizer=${LOCALIZERS}  mode=${MODES}  保存先の日付=${DATE}"
echo "呼ぶサービス: emcl2 → /global_localization、amcl → /reinitialize_global_localization（どちらも std_srvs/Empty、引数なし）"

"${HERE}/run_all_conditions.bash" ${EPISODES}
status=$?

OUTPUT_ROOT=$(python3 -c "
import yaml, os, sys
print(os.path.expanduser(yaml.safe_load(open(sys.argv[1]))['output_root']))" "${CONFIG}")

# エピソードごとの表（回復の定義は record_environment.py の episode_outcome と同じ）
python3 - "${OUTPUT_ROOT}/${DATE}" "${HERE}" <<'EOF'
import csv, json, sys
from pathlib import Path
root = Path(sys.argv[1])
sys.path.insert(0, sys.argv[2])
from record_environment import episode_outcome

print(f'\n=== 全域リセットの結果（{root}）')
print('回復：リセット後に一度 kidnapped になり、その後最後まで normal（0.2 m・10° 以内）が続いたもの')
header = ['条件', 'エピソード', 'リセット時刻[s]', 'リセット前の誤差[m]', '最大の誤差[m]',
          '最後の誤差[m]', '最後の向きの誤差[°]', '結果', '回復時間[s]']
print(' | '.join(header))
totals = {}
for cond in sorted(p for p in root.iterdir() if p.is_dir() and p.name != 'logs'):
    for ep in sorted(cond.glob('ep_*')):
        info = json.loads((ep / 'episode.json').read_text())
        with open(ep / 'metadata.csv') as f:
            rows = list(csv.DictReader(f))
        post = [r for r in rows if r['phase'] == 'post']
        out = episode_outcome(rows)
        if not out['kidnapped']:
            result = 'ずれず'
        elif out['recovered']:
            result = '回復'
        else:
            result = '回復せず'
        totals.setdefault(cond.name, []).append((result, out['recovery_sec']))
        ev = info.get('event', {})
        last = post[-1] if post else None
        print(' | '.join(str(v) for v in [
            cond.name, ep.name, ev.get('t_episode', '-'), ev.get('err_pos_before_m', '-'),
            max((float(r['err_pos_m']) for r in post), default='-'),
            last['err_pos_m'] if last else '-', last['err_yaw_deg'] if last else '-',
            result, out['recovery_sec'] if out['recovery_sec'] is not None else '-']))
print()
for cond, res in totals.items():
    n = len(res)
    rec = [t for r, t in res if r == '回復']
    counts = {k: sum(1 for r, _ in res if r == k) for k in ('回復', '回復せず', 'ずれず')}
    mean = f'{sum(rec) / len(rec):.1f} s（{min(rec)}〜{max(rec)} s）' if rec else '-'
    print(f'{cond}：{n} 回中 回復 {counts["回復"]}・回復せず {counts["回復せず"]}・ずれず {counts["ずれず"]}、'
          f'回復時間 {mean}')
EOF

exit ${status}
