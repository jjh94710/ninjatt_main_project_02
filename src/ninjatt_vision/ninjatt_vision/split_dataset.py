"""촬영본을 YOLO 학습 구조로 분할한다 (ROS 비의존).

    ros2 run ninjatt_vision split_dataset
    python3 -m ninjatt_vision.split_dataset --val-ratio 0.2

핵심: train/val 을 '지점 단위'로 나눈다.
같은 지점에서 연속으로 찍은 프레임은 서로 거의 같은 그림이다.
무작위로 섞어 나누면 val 에 train 과 사실상 동일한 이미지가 들어가
mAP 0.99 가 나오고 실기에서는 무너진다. 12일 프로젝트에서 가장 흔한 실패다.

입력  ~/ninjatt_dataset/raw/<태그>/*.jpg + 같은 이름의 *.txt (YOLO 라벨)
      ~/ninjatt_dataset/raw/manifest.csv
출력  ~/ninjatt_dataset/yolo/{train,val}/{images,labels} + data.yaml
"""

from __future__ import annotations

import argparse
import csv
import os
import random
import shutil
from collections import defaultdict

CLASS_NAMES = ['fire_extinguisher', 'extinguisher_stand', 'extinguisher_sign']


def find_label(raw_dir: str, rel_image: str) -> str | None:
    """이미지와 짝이 되는 YOLO 라벨(.txt) 경로. 없으면 None."""
    base = os.path.splitext(rel_image)[0]
    for cand in (os.path.join(raw_dir, base + '.txt'),
                 os.path.join(raw_dir, 'labels', base + '.txt')):
        if os.path.exists(cand):
            return cand
    return None


IMG_EXT = ('.jpg', '.jpeg', '.png', '.bmp')


def read_manifest(raw_dir: str):
    """manifest.csv 를 읽는다. 없으면 이미지 파일을 직접 훑는다.

    dataset_capture 로 찍은 것은 manifest 에 지점 정보가 들어 있어
    '지점 단위' 분할이 가능하다.
    조원이 따로 촬영한 사진처럼 manifest 가 없는 경우에는 지점을 알 수 없어
    무작위 분할로 떨어진다. 이 경우 val 점수가 실제보다 높게 나올 수 있다
    (같은 자리에서 연속 촬영한 프레임이 train 과 val 에 섞이므로).
    """
    path = os.path.join(raw_dir, 'manifest.csv')
    if os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            return list(csv.DictReader(f)), True

    rows = []
    for dirpath, _dirs, files in os.walk(raw_dir):
        for name in sorted(files):
            if not name.lower().endswith(IMG_EXT):
                continue
            rel = os.path.relpath(os.path.join(dirpath, name), raw_dir)
            group = os.path.dirname(rel) or 'root'
            rows.append({'file': rel, 'tag': group, 'point': group, 'state': group})

    if not rows:
        raise SystemExit('이미지를 찾지 못했다: %s' % raw_dir)
    return rows, False


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--raw', default=os.path.expanduser('~/ninjatt_dataset/raw'))
    ap.add_argument('--out', default=os.path.expanduser('~/ninjatt_dataset/yolo'))
    ap.add_argument('--val-ratio', type=float, default=0.2)
    ap.add_argument('--seed', type=int, default=42)
    ap.add_argument('--require-label', action='store_true',
                    help='라벨(.txt)이 있는 이미지만 사용한다. 라벨링 도중인 폴더에 필수. '
                         '라벨 없는 이미지를 넣으면 YOLO 가 그것을 배경으로 학습해 '
                         '"여기엔 대상이 없다" 를 잘못 배운다.')
    args = ap.parse_args()

    rows, has_manifest = read_manifest(args.raw)
    by_point = defaultdict(list)
    for r in rows:
        by_point[r.get('point') or 'unknown'].append(r)

    points = sorted(p for p in by_point if not p.startswith('negative'))
    negatives = [p for p in by_point if p.startswith('negative')]

    # 지점이 3개 미만이면 지점 단위로 나눌 수 없다.
    # (예: 폴더가 정상/비정상 둘뿐이면 val 이 한쪽 클래스로만 채워진다)
    random_split = not has_manifest or len(points) < 3
    val_points = set()

    if random_split:
        print('무작위 분할로 진행한다 (지점 %d 개).' % len(points))
        print('  주의: 같은 자리에서 연속 촬영한 프레임이 train 과 val 에 섞이면')
        print('        val 점수가 실제보다 높게 나온다. mAP 를 그대로 믿지 말 것.')
        print('        실제 성능은 로봇에서 inspect_point 의 검출률로 확인한다.')
    else:
        random.Random(args.seed).shuffle(points)
        n_val = max(1, round(len(points) * args.val_ratio))
        val_points = set(points[:n_val])
        print('지점 %d 개 -> train %d / val %d' % (len(points), len(points) - n_val, n_val))
        print('  val 지점: %s' % (', '.join(sorted(val_points)) or '없음'))

    if negatives:
        print('  negative 태그 %d 개는 비율대로 나눈다' % len(negatives))

    for split in ('train', 'val'):
        for sub in ('images', 'labels'):
            os.makedirs(os.path.join(args.out, split, sub), exist_ok=True)

    counts = {'train': 0, 'val': 0}
    skipped_no_label = 0
    unlabeled = {'train': 0, 'val': 0}
    class_hist = {'train': defaultdict(int), 'val': defaultdict(int)}
    rng = random.Random(args.seed)

    for point, items in by_point.items():
        for r in items:
            rel = r['file']
            src_img = os.path.join(args.raw, rel)
            if not os.path.exists(src_img):
                continue

            # 라벨 검사는 이미지 복사보다 먼저 해야 한다.
            # 복사 뒤에 걸러내면 라벨 없는 이미지만 남아 YOLO 가 배경으로 학습한다.
            label = find_label(args.raw, rel)
            if args.require_label and label is None:
                skipped_no_label += 1
                continue

            if random_split or point.startswith('negative'):
                split = 'val' if rng.random() < args.val_ratio else 'train'
            else:
                split = 'val' if point in val_points else 'train'

            flat = rel.replace(os.sep, '_').replace('/', '_')
            shutil.copy2(src_img, os.path.join(args.out, split, 'images', flat))

            dst_label = os.path.join(args.out, split, 'labels',
                                     os.path.splitext(flat)[0] + '.txt')
            if label:
                shutil.copy2(label, dst_label)
                with open(label, encoding='utf-8') as f:
                    for line in f:
                        if line.strip():
                            class_hist[split][int(line.split()[0])] += 1
            else:
                # 라벨 없는 이미지 = negative. YOLO 는 빈 txt 를 배경으로 학습한다.
                open(dst_label, 'w').close()
                unlabeled[split] += 1

            counts[split] += 1

    data_yaml = os.path.join(args.out, 'data.yaml')
    with open(data_yaml, 'w', encoding='utf-8') as f:
        f.write('path: %s\n' % args.out)
        f.write('train: train/images\n')
        f.write('val: val/images\n\n')
        f.write('names:\n')
        for i, name in enumerate(CLASS_NAMES):
            f.write('  %d: %s\n' % (i, name))

    print('\n분할 결과')
    for split in ('train', 'val'):
        print('  %-5s 이미지 %4d (라벨 없음 %d)' % (split, counts[split], unlabeled[split]))
        for i, name in enumerate(CLASS_NAMES):
            n = class_hist[split][i]
            flag = '  <-- 없음' if n == 0 else ''
            print('        %-22s %4d%s' % (name, n, flag))

    for i, name in enumerate(CLASS_NAMES):
        if class_hist['val'][i] == 0 and class_hist['train'][i] > 0:
            print('\n경고: "%s" 가 val 에 하나도 없다. --seed 를 바꿔 다시 나눌 것.' % name)

    print('\ndata.yaml: %s' % data_yaml)
    print('학습:')
    print('  yolo detect train model=yolo11n.pt data=%s epochs=120 imgsz=640 '
          'batch=16 patience=30' % data_yaml)


if __name__ == '__main__':
    main()
