# VLM の判定 1 回分（vlm_judge_node が出す）
# 送ったときに status=sent、応答が返ったら（失敗も含めて）status=done で同じ id をもう一度出す

uint32 id                          # 送った順の通し番号（0 から）
string status                      # sent / done
builtin_interfaces/Time stamp      # 判定した重畳画像の時刻（スキャンの時刻）
string label                       # normal / kidnapped / none（読めない・失敗・まだ返っていない）
string raw_verdict                 # 応答の「判定：」行の中身（正常 / 誘拐状態）
float32 latency_sec                # 送ってから応答が返るまで [s]

# 送った瞬間に、画像の時刻で TF から控えた位置
bool pose_valid
geometry_msgs/Pose2D map_pose      # map→base_footprint（MCL の推定位置）
geometry_msgs/Pose2D odom_pose     # odom→base_footprint（オドメトリ）

string model
string prompt_file
