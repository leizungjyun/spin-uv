# scripts/

注意这里的模糊处理用的都是EgoBlur

---
### 输出结构

```
annotation_ready/
├── manifests/
│   └── sampling_manifest.csv   ← 每张图的元数据 + split (fine|coarse)
├── fine/                        ← 整个精标池, 直接拖进 Roboflow Fine Project
│   ├── seq19700101_085840_f000000.png
│   └── ...
└── coarse/                      ← 整个粗标池, 直接拖进 Roboflow Coarse Project
    └── ...
```

### 一键试跑 (dry run)

```bash
python scripts/organize_for_annotation.py \
    --dataset-root  C:/Users/zirui/Desktop/dataset_sequences \
    --output-root   C:/Users/zirui/Desktop/annotation_ready \
    --dry-run
```

### 正式跑 (默认参数)

```bash
python scripts/organize_for_annotation.py \
    --dataset-root  C:/Users/zirui/Desktop/dataset_sequences \
    --output-root   C:/Users/zirui/Desktop/annotation_ready
```

### 采样参数

按**帧间隔**采样 (因每个 sequence 时间较短, frame-based 比 time-based 更直观).

| 参数 | 默认 | 含义 | 何时调 |
|------|------|------|--------|
| `--fine-every-n 30`    | 每 30 帧抽 1 帧精标         | 想多 fine → 调小 (15-20); 想少 → 调大 (60+) |
| `--coarse-every-n 10`  | 在 fine 剩余里, 每 10 帧抽 1 | 想多 coarse → 调小; 想少 → 调大 |
| `--min-gap-frames 5`   | coarse 距 fine 最小 5 帧间隔 | 防 train/test 泄漏, **别小于 3** |

### Manifest 字段

| 字段 | 含义 |
|------|------|
| `new_name`        | Roboflow 里看到的文件名 (=可反查) |
| `sequence`        | 原 sequence 目录名 |
| `frame_id`        | 原 frame_index.csv 行 ID |
| `relative_time_s` | 原帧的相对时间戳 (留作 IAA / split 用) |
| `split`           | fine \| coarse |
| `original_rgb`    | 原始 PNG 绝对路径 (导出后对回 depth/IR 用) |


