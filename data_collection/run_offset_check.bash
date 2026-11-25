#!/bin/bash
# initialpose をずらして置いたときに emcl2 が戻れるかの確かめ（2026/11/25〜）
# 本番の方式（最後に正常だった位置＋オドメトリでたどった点に /initialpose）では、オドメトリのずれの分だけ
# 本当の位置からずれた点に置くことになる。そのずれを、本当の位置から位置 d m／向き θ° ずらして代わりに作る。
# 置いた後に広げるのは emcl2 の膨張リセット（改造しない）。
# 中身は、条件ごとに kidnap_types を 1 種類・量固定に書き換えた設定で run_all_conditions.bash（mode=initialpose）を呼ぶだけ。
#
# 使い方（ワークスペースを source してから）:
#   ./run_offset_check.bash        # 本番（各条件 collection_offset.yaml の episodes 数、既定 10）
#   ./run_offset_check.bash 1      # 試し（各条件 1 エピソード）
#   POS_OFFSETS="1 2" YAW_OFFSETS="" ./run_offset_check.bash   # 条件を絞る
#   POS_OFFSETS="" YAW_OFFSETS="" BOTH_OFFSETS="1:30 2:90" ./run_offset_check.bash   # 位置と向きを両方ずらす（d:θ）
#
# 1 エピソード：保存しない走行 6 秒 → 記録 10 秒 → ずらした点へ /initialpose → 60 秒記録
# 保存先：dataset/<日付>_offset/{pos_<d>m,yaw_<θ>deg,both_<d>m_<θ>deg}/emcl2_initialpose/ep_XXX/
# 両方ずらす条件では、向きはいつも +θ（左回り）にずらす（既存の small の yaw_deg を [θ, θ] に固定するため）

set -u

HERE=$(cd "$(dirname "$0")" && pwd)
EPISODES=${1:-}
POS_OFFSETS=${POS_OFFSETS-"1 2 3 4"}
YAW_OFFSETS=${YAW_OFFSETS-"15 30 60 90"}
BOTH_OFFSETS=${BOTH_OFFSETS-""}
BASE_DATE=${DATE:-$(date +%Y_%m%d)_offset}
BASE_CONFIG="${HERE}/config/collection_offset.yaml"

if ! ros2 pkg prefix vlm_kidnapping_detect > /dev/null 2>&1; then
    echo "vlm_kidnapping_detect が見つかりません。ワークスペースの install/setup.bash を source してください" >&2
    exit 1
fi
OUTPUT_ROOT=$(python3 -c "
import yaml, os, sys
print(os.path.expanduser(yaml.safe_load(open(sys.argv[1]))['output_root']))" "${BASE_CONFIG}")
ROOT="${OUTPUT_ROOT}/${BASE_DATE}"
mkdir -p "${ROOT}/configs"

conditions=()
for d in ${POS_OFFSETS}; do conditions+=("pos ${d}"); done
for t in ${YAW_OFFSETS}; do conditions+=("yaw ${t}"); done
for b in ${BOTH_OFFSETS}; do conditions+=("both ${b}"); done

status=0
for c in "${conditions[@]}"; do
    set -- ${c}
    kind=$1; value=$2
    case "${kind}" in
        pos) name="pos_${value}m" ;;
        yaw) name="yaw_${value}deg" ;;
        both) name="both_${value%%:*}m_${value##*:}deg" ;;
    esac
    cfg="${ROOT}/configs/${name}.yaml"
    python3 - "${BASE_CONFIG}" "${cfg}" "${kind}" "${value}" <<'EOF'
import sys, yaml
src, dst, kind, value = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
cfg = yaml.safe_load(open(src))
if kind == 'both':
    d, t = (float(x) for x in value.split(':'))
    cfg['kidnap_types'] = {'small': {'distance_m': [d, d], 'yaw_deg': [t, t]}}
elif kind == 'pos':
    value = float(value)
    cfg['kidnap_types'] = {'small': {'distance_m': [value, value], 'yaw_deg': [0.0, 0.0]}}
else:
    value = float(value)
    cfg['kidnap_types'] = {'rotation': {'abs_yaw_deg': [value, value]}}
yaml.safe_dump(cfg, open(dst, 'w'), allow_unicode=True, sort_keys=False)
EOF
    echo
    if [ "${kind}" = both ]; then
        echo "##### 条件 ${name}：/initialpose を本当の位置から ${value%%:*} m（方向ランダム）ずらし、向きも +${value##*:}°（左回り）ずらして送る"
    elif [ "${kind}" = pos ]; then
        echo "##### 条件 ${name}：/initialpose を本当の位置から ${value} m（方向ランダム）ずらした点に送る。向きはそのまま"
    else
        echo "##### 条件 ${name}：/initialpose を本当の位置のまま、向きだけ ${value}°（左右ランダム）ずらして送る"
    fi
    CONFIG="${cfg}" LOCALIZERS=emcl2 MODES=initialpose DATE="${BASE_DATE}/${name}" \
        "${HERE}/run_all_conditions.bash" ${EPISODES} || status=$?
done

# 条件ごとの表（回復の定義は record_environment.py の episode_outcome と同じ）
python3 - "${ROOT}" "${HERE}" <<'EOF'
import csv, json, sys
from pathlib import Path
root = Path(sys.argv[1])
sys.path.insert(0, sys.argv[2])
from record_environment import episode_outcome

def key(p):
    parts = p.name.split('_')
    order = {'pos': 0, 'yaw': 1, 'both': 2}[parts[0]]
    return (order, [float(v.rstrip('mdeg')) for v in parts[1:]])

print(f'\n=== 結果（{root}）')
print('回復：送った後に一度 kidnapped になり、その後最後まで normal（0.2 m・10° 以内）が続いたもの')
print('条件 | エピソード | 実際のずれ[m] | 実際の向きのずれ[°] | 最後の誤差[m] | 最後の向きの誤差[°] | 結果 | 回復時間[s]')
totals = {}
for cond in sorted((p for p in root.iterdir() if p.is_dir() and p.name not in ('configs', 'figures')), key=key):
    for ep in sorted((cond / 'emcl2_initialpose').glob('ep_*')):
        info = json.loads((ep / 'episode.json').read_text())
        rows = list(csv.DictReader(open(ep / 'metadata.csv')))
        post = [r for r in rows if r['phase'] == 'post']
        out = episode_outcome(rows)
        result = '回復' if out['recovered'] else ('回復せず' if out['kidnapped'] else 'ずれず')
        totals.setdefault(cond.name, []).append((result, out['recovery_sec']))
        ev, last = info.get('event', {}), (post[-1] if post else None)
        print(' | '.join(str(v) for v in [
            cond.name, ep.name, ev.get('displacement_m', '-'), ev.get('rotation_deg', '-'),
            last['err_pos_m'] if last else '-', last['err_yaw_deg'] if last else '-',
            result, out['recovery_sec'] if out['recovery_sec'] is not None else '-']))
print()
for cond, res in totals.items():
    rec = [t for r, t in res if r == '回復']
    cnt = {k: sum(1 for r, _ in res if r == k) for k in ('回復', '回復せず', 'ずれず')}
    mean = f'{sum(rec) / len(rec):.1f} s（{min(rec)}〜{max(rec)} s）' if rec else '-'
    print(f'{cond}：{len(res)} 回中 回復 {cnt["回復"]}・回復せず {cnt["回復せず"]}・ずれず {cnt["ずれず"]}、回復時間 {mean}')
EOF

exit ${status}
