# 誘拐の確率と復帰の段階（kidnap_recovery_node が出す）

builtin_interfaces/Time stamp      # 最後に更新に使った画像の時刻
float64 probability                # 誘拐の確率
uint8 stage                        # 0=監視中, 1=/initialpose で戻した後, 2=/global_localization の後
bool holding                       # リセット後に待っている間 true（vlm_judge_node は画像を送らない）
builtin_interfaces/Time hold_until # この時刻より前の画像の判定は更新に使わない
bool dry_run                       # true ならリセットを呼んでいない
