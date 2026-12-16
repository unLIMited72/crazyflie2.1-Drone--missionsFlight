#!/usr/bin/env python3
import argparse,json,hashlib,csv
from pathlib import Path
import numpy as np

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);a=ap.parse_args();out=a.out;rp=out/'reports';r=json.loads((rp/'calibration_report.json').read_text());h=r['historical_comparison'];e=r['expanded_holdout_audit'];b=r['stability'];au=r['audit'];K=np.array(r['K']);D=np.array(r['D']);r['status']='PROVISIONAL_CROSS_SESSION_DISAGREEMENT_UNRESOLVED';r['user_confirmations']={'square_mm':60,'exposure_gain_changed':False,'distances_independently_measured':False,'lens_camera_or_board_changed_between_Nov15_Nov16':False};r['confidence_statement']='Numerical calibration reproducible, but focal/metric agreement across sessions unresolved; experimental candidate only.'
 (rp/'calibration_report.json').write_text(json.dumps(r,indent=2))
 artifact=out/'results/camera_160x160.yaml';x=json.loads(artifact.read_text());x['status']=r['status'];x['confidence_statement']=r['confidence_statement'];artifact.write_text(json.dumps(x,indent=2))
 (out/'results/diagnostic_three_session_fit.json').write_text(json.dumps(h['pooled_sensitivity_only'],indent=2))
 cvrows='\n'.join(f"| {x['strategy']} | {x['model']} | {x['full_train_rms']:.6f} | {x['cv_rms']:.6f} |" for x in r['model_comparisons'])
 crosstable='\n'.join(f"| {x['dataset']} | {x['camera']} | {x['rms_px']:.6f} |" for x in h['comparison'])
 warnings='\n'.join('- '+w for w in r['warnings'])
 text=f'''# HM01B0 추가 녹화 재보정 및 3개 세션 교차 검증

**최종 판정: 수치 추정 완료 / 개발·분석용 잠정값 / 세션 간 초점거리 불일치 미해결.**

이번에는 11월 16일 두 세션으로 학습 80장(새 자료 60 + 이전 자료 20)을 선택하고, 이후 사용자가 제공한 11월 15일 결과와 원본도 별도 재현·교차 검증했다. 기존 `auto_calibration/results`, `auto_calibration_2`, 원본 녹화 파일은 수정하지 않았다. 이번 산출물은 `{out.resolve()}` 아래에 있다.

사용자 확인: 칸 크기 60mm; 노출/gain 변경 없음; 11월 15~16일 사이 렌즈·카메라·체커보드·부착 상태 변경 없음; 촬영 거리는 대략적인 배치이며 줄자로 잰 정답이 아님.

## 이번 11월 16일 자료 기준 잠정 후보

160×160 Mono8 원본 픽셀 좌표, 내부 코너 5×4, 크기·방향 변경 없이 사용했다.

```text
K = {np.array2string(K,precision=8)}
D = {np.array2string(D,precision=10)}
```

D 순서는 [k1,k2,p1,p2,k3]다. **k2,p1,p2,k3=0은 선택한 단순 모델에서 고정한 값**이며, 실제 왜곡이 정확히 0이라는 측정 결과가 아니다. 최종 후보는 방사 1계수 모델이다. 복잡한 모델이 내부 검증에서 아주 조금 더 낮은 오차를 냈으나, 0.01px 허용 범위 안에서 가장 단순한 모델을 택했다. 이는 사전에 정한 모델 선택 규칙이며 마지막 검증 영상을 이용한 선택이 아니다.

| 항목 | 결과 |
|---|---:|
| 새 녹화 PNG | 23,919장, 모두 160×160 uint8 단일 채널 |
| 새 녹화 길이 / 평균 저장률 | 483.88977초 / 49.42861 FPS |
| 최종 모델 선택 전 새 영상 코너 탐색 | 3,170장 중 500장 검출, 459장 품질 통과 |
| 이후 검증 구간 전수 탐색 포함 새 영상 탐색 | {e['total_new_frames_detection_tested']}장 중 {e['new_detected']}장 검출, {e['new_accepted']}장 통과 |
| 마지막 90초 전수 검사 | {e['holdout_all_raw_frames_tested']}장 |
| 학습 / 최종 고정 검증 | {r['train_count']} / {r['validation_count']}장 |
| 학습 RMS | {r['training_rms_px']:.6f}px |
| 최종 검증 RMS | {r['validation_rms_px']:.6f}px |
| 포즈 적합에 쓰지 않은 검증 코너 RMS | {r['holdout_unfitted_corner_rms_px']:.6f}px |
| 재투영 기준 이상치 추가 제거 | {len(r['outliers'])}장 |
| 학습 코너 convex hull의 화면 면적 | {r['corner_hull_fraction']:.2%} |
| 원본 SHA256 검사 합계 | {au['originals_total_checked']+h['all_historical_png_hashes_checked']:,}장, 변경 없음 |

새 영상의 미검출이 많은 것은 탐색을 어려운 장거리·후반 구간에 집중했기 때문이다. 미탐색 영상은 실패로 세지 않았다. 후반 90초를 전수 탐색해도 동일 자세·시간 근접 프레임을 제외하면 검증 5장 외에 추가 독립 자세를 확보하지 못했다. 5장을 10~20장으로 인위적으로 채우지 않았다.

## 검증 분리와 실제 반복 횟수

- 새 세션의 마지막 90초, 393.88977초 이후를 모델 적합 전에 검증 구간으로 예약했다. 학습 경계에 3초 guard를 적용했다.
- 검증 프레임 최소 간격 2초, 학습/검증 사이 코너 배열 RMS <2.5px 및 면적비 유사 조건에 해당하는 중복을 제외했다.
- 최종 검증 5장은 433.294342~454.875732초에 분포한다. 예전 1.13초 구간보다 넓지만, 검증 수량·위치·자세 다양성은 여전히 부족하다.
- 새 학습만 사용한 모델과 이전 학습 자료를 합친 모델을 **동일한 새 학습 내부 5개 연속 시간 블록**에서 비교했다. 4종 왜곡 모델 × 2종 학습 구성 × 5fold = 40회 내부 검증 보정이다.
- 선택 모델은 기본 초기화, f=60/84/110/140px, 이전 K를 이용한 **6회 초기값 검증**에서 같은 해로 수렴했다. 명목 84px를 강제하지 않았다.
- **10초 시간 블록 부트스트랩 60회**, **75% 무작위 부분집합 15회**, 전반/후반 및 덜 포화된 부분집합을 추가 계산했다.
- 마지막 검증에서는 K,D를 고정하고 각 사진의 pose만 다시 적합했다.
- 더 엄격한 보조 검증은 코너 10개로 pose를 적합하고 나머지 10개를 예측했다. 반대 조합도 반복했다. 이 오차가 {r['holdout_unfitted_corner_rms_px']:.6f}px다. 이것도 실측 거리 정답 검증은 아니다.
- 11월 15일 학습 60장은 현재 Python/OpenCV로 코너를 다시 검출했다. 저장 코너와 차이가 0이었고, 과거 K≈87px도 재현됐다.
- 11월 15일 학습 60 + 11월 16일 학습 80의 140장 통합 보정 및 고정 초점거리 9값 × 3개 자료 구성의 **27회 초점거리 민감도 분석**을 진단용으로 추가했다. 이미 확인한 검증 오차로 최종 후보를 다시 고르지 않았다.

## 학습 내부 모델 비교

| 학습 구성 | 모델 | 학습 RMS px | 5fold 검증 RMS px |
|---|---|---:|---:|
{cvrows}

`new_only`는 새 학습 60장, `combined`는 새 60 + 이전 20장이다. 5fold 지표는 각 fold RMS의 제곱 평균에 제곱근을 취한 값이다. 선택 모델은 `{r['strategy']}/{r['model']}`이다. 5계수 자유 모델의 K,D는 JSON 보고서에 모두 보존했다.

## 재투영 잔차와 안정성

학습 영상별 RMS 최소/중앙값/P95/최대는 {au['distributions']['train']['view_rms_min_median_p95_max']}px다. 전체 코너 잔차 중앙값/P95/최대는 {au['distributions']['train']['corner_error_median_p95_max']}px다. 즉 평균 RMS가 작아도 일부 코너는 2px 이상 벗어났다. 이를 숨기거나 임의로 제거하지 않았다.

검증 영상별 RMS 최소/중앙값/P95/최대는 {au['distributions']['validation']['view_rms_min_median_p95_max']}px다. 녹색 원은 검출점, 빨간 십자는 재투영점인 개별 확대 이미지를 `figures/reprojection/`에 저장했다. `per_corner_reprojection.csv`에는 모든 선택 코너의 원래 좌표·투영 좌표·x/y 잔차가 들어 있다.

60회 부트스트랩의 fx/fy/cx/cy 표준편차는 각각 {b['std'][0]:.3f}/{b['std'][1]:.3f}/{b['std'][2]:.3f}/{b['std'][3]:.3f}px다. fx의 2.5~97.5 백분위는 {b['percentile_2_5'][0]:.3f}~{b['percentile_97_5'][0]:.3f}px다. 이 구간은 선택된 데이터·모델에 조건부이며 실제 거리 오차의 신뢰구간이 아니다.

전반/후반 부분집합의 주점 차이는 x {au['temporal_half_principal_point_range_px'][0]:.3f}px, y {au['temporal_half_principal_point_range_px'][1]:.3f}px다. 주점은 촬영 조건에 민감하다. 포화가 적은 14장만 사용하면 fx≈104px까지 변해, 특정 부분집합을 선택하면 더 좋은 정답이 나온다고 볼 근거가 없다. 이 분석 결과로 임계값을 다시 조정하지 않았다.

학습 포화 비율 중앙값은 {au['training_saturation_median']:.2%}다. 노출/gain을 바꾸지 않았으므로 흰 칸 포화 문제가 해결된 것은 아니다. 전체 체커보드의 흰 칸이 포화된 자료를 탐색적으로 활용하기 위해 이전 실행과 같은 포화 상한 65%를 유지했으며, 코너 검출 일치도·기하·대비·클리핑 검사를 병행했다. 따라서 최종 상태는 잠정이다.

## 11월 15일 87px와 이번 95px의 차이 — 가장 중요한 제한

사용자가 추가로 제공한 `auto_calibration_2`와 11월 15일 원본을 직접 읽었다. 이전 결과는 실제로 재현되며, 파일 이동·OpenCV 코너 배열 형식 때문인 차이는 아니다. 카메라·렌즈·보드 변경이 없었다는 사용자 확인도 반영했다.

**같은 관측 코너에 각 K,D를 고정하고 pose만 다시 맞춘 비교:**

| 평가 자료 | 카메라 파라미터 | RMS px |
|---|---|---:|
{crosstable}

11월 15일 검증 15장은 87px와 95px 모두 약 0.068px로 맞는다. 따라서 그 낮은 RMS로 둘 중 어느 초점거리가 실제로 옳은지 판별할 수 없다. 새 검증 5장도 차이는 작다. 검증의 제한된 자세·패턴 크기와 pose의 자유도가 초점거리 차이를 가릴 수 있다. 보드 평탄도·포화 등 체계적 오차가 어느 정도 원인인지는 이 자료만으로 확정하지 않았다.

초점거리 차이는 fx {h['current_vs_historical_focal_relative_difference'][0]:.2%}, fy {h['current_vs_historical_focal_relative_difference'][1]:.2%}다. 같은 새 검증 영상에 두 파라미터를 적용한 보드 Z 추정은 약 7.6~8.5% 달라졌다. 실제 거리 정답이 없으므로 어느 쪽 거리 추정이 맞는지 알 수 없다.

세 세션의 학습 140장을 통합하면 fx={h['pooled_sensitivity_only']['K'][0][0]:.6f}, fy={h['pooled_sensitivity_only']['K'][1][1]:.6f}px, 학습 RMS={h['pooled_sensitivity_only']['training_rms']:.6f}px가 나온다. 단순 평균은 아니고 실제 재보정 결과지만, 자료 구성에 따라 달라지는 절충값이다. 이것을 자동으로 정답으로 승격하지 않았으며 `results/diagnostic_three_session_fit.json`에 진단용으로 저장했다.

**결론: 최신 95px 후보는 현재 세션 기반 개발·비교용으로 제공하지만, 세션 간 8.7% 차이가 해결된 실측 카메라 파라미터라고 주장하지 않는다.** 낮은 RMS를 근거로 정밀 거리·착륙·좁은 통과 미션에 충분하다고 판단할 수 없다. 이전 “개발·초기 실험용으로 가능”이라는 평가는 이 제한 아래에서만 해석해야 한다.

## 거리·자세 및 다음에 필요한 검증

최종 학습에서 추정된 Z 범위는 {r['estimated_train_z_range_m']}m, tilt 범위는 {r['estimated_train_tilt_range_deg']}도다. 새 세션의 모든 품질 통과 후보도 약 0.50~1.28m로 추정되며 1.5m 이상 후보는 없다. 실제 촬영 거리가 틀렸다고 단정하는 것이 아니라, 검출된 보드 자료로 1.5~2m 정확도를 뒷받침하지 못한다는 뜻이다.

학습의 55/80장이 tilt 15도 미만이고, 45도 이상은 없다. 화면 중앙 또는 중심 가로·세로 축 주변에 많이 분포한다. 검증에는 우측·하단 보드 중심이 없다. 새 영상의 후반에서 카메라 시점이 바뀌었지만, 카메라 위치 변화 자체는 내부 파라미터 변경을 의미하지 않는다.

다음 우선순위는 더 많은 연속 영상 자체가 아니라 **① 포화 없는 촬영 ② 평평한 보드의 충분한 좌우/상하 기울기 ③ 실제 거리 기준**이다. 줄자로 측정한 정지 보드를 예를 들어 0.5m/1.0m에서 중앙·좌·우에 두고 각 파라미터의 거리 편향부터 비교해야 한다. 렌즈 앞면 등 거리 기준점을 명시한다. 1.5m/2m는 현재 해상도에서 검출 가능한 충분한 표적 크기로 별도 시험한다. 필요한 임무 오차 허용범위는 여기서 임의로 정하지 않았다.

## 파일·적용·재현

- `results/camera_160x160.yaml`, `.npz`: 이번 11월 16일 기반 잠정 후보 K,D.
- `results/camera_info_ros2.yaml`: 동일 후보의 K,D,R,P. `R=I`, `P=[원본 K|0]`.
- `results/diagnostic_three_session_fit.json`: 세 세션 140장 통합 민감도 결과, 최종 확정값 아님.
- `reports/calibration_report.json`: 모델 비교, 반복 추정, 교차 세션 결과를 포함한 전체 보고서.
- `reports/historical_cross_projection.csv`, `historical_comparison.json`: 과거 결과 재현 및 같은 영상 비교.
- `reports/per_view_errors.csv`, `per_corner_reprojection.csv`, `residual_by_pose_bins.csv`.
- `reports/selected_frames.csv`, `selected_corners.json`, `candidate_decisions.csv`.
- `reports/new_all_images.csv`, `new_inventory.json`, `final_audit.json`: 원본 검사·해시·테스트.
- `figures/calibration_diagnostics.png`, `historical_cross_projection.png`, `focal_profile_training_only.png`.
- `figures/original_previous_new_sameK_new_alpha1.png`: 왼쪽부터 원본 / 이전 K,D로 보정하되 출력은 새 원본 K / 새 K,D로 보정하고 출력 원본 K / 새 K,D에 alpha=1 새 K 적용.
- `figures/reprojection/`: 선택한 고오차 영상과 모든 최종 검증 영상의 4배 확대 재투영 표시.

alpha=1 새 K는 fx={r['new_K_alpha1'][0][0]:.5f}, fy={r['new_K_alpha1'][1][1]:.5f}, cx={r['new_K_alpha1'][0][2]:.5f}, cy={r['new_K_alpha1'][1][2]:.5f}이며 ROI={r['roi_alpha1']}다. remap의 유효 원본 참조 비율은 {r['remap_valid_fraction']:.2%}다. 이 표시용 새 K를 원본 K와 혼동하지 않는다. 보간과 검은 테두리가 발생한다.

원본 영상의 PnP에는 원본 K,D를 사용한다. 보정된 영상의 PnP에는 해당 출력 K와 D=0을 사용한다. 센서 반전을 다시 적용하지 않는다. 카메라→기체 외부 변환, 실제 ROS2/기체 적용 및 비행 검증은 이번 작업에서 수행하지 않았다. 과거 미션 코드 검토 내용은 참고했지만 이번에는 미션 파일을 수정하지 않았다.

재현 명령 (기존 결과를 덮어쓰지 않고 새 폴더 생성):

```bash
cd /home/lab/NanoCockpit_Calibration
bash auto_calibration/recalibration_20261116_145655/scripts/run.sh auto_calibration/reproduction_new
```

기존 뷰어 Python/OpenCV/NumPy를 사용하며 새 패키지를 설치하지 않았다. 현재 세션 데이터에 맞춘 재현 스크립트다. 학습·모델 선택용 검출 목록은 `new_detection_model_selection.json`으로 고정하고, 이후 검증 전수 탐색은 `new_detection.json`에 별도로 기록해 최종 K,D를 바꾸지 않았다.

합성 카메라 복원, YAML/NPZ 일치, 양의 깊이, 검증 시간 guard·최소 간격·기하 중복 제외, 원본 SHA256, 전체 및 코너별 RMS 재계산 검사를 통과했다. 통과는 구현과 내부 일관성 검사에 대한 것이며 미션 거리 정확도 합격을 의미하지 않는다.
'''
 (out/'README.md').write_text(text)
 # Explicit inventory and per-image disposition, including unsampled originals.
 source_manifests=[('2026-11-16-14-29-08',Path('auto_calibration/run_02/reports/all_images.csv')),('2026-11-16-14-56-55',rp/'new_all_images.csv'),('2026-11-15-22-05-10',Path('auto_calibration_2/reports/image_inventory.csv'))]
 selected={x['filename'] for x in json.loads((rp/'selected_corners.json').read_text())}
 decisions={x['filename']:x['reason'] for x in csv.DictReader((rp/'candidate_decisions.csv').open())}
 for row in json.loads((rp/'new_detection.json').read_text()):
  key=row['session']+'__'+row['filename']
  if key not in decisions:decisions[key]=row['reason'] or 'valid_after_model_freeze_not_selected'
 rejects=[];inventories=[]
 for session,manifest in source_manifests:
  rows=list(csv.DictReader(manifest.open()));inventories.append({'session':session,'images':len(rows),'source_manifest':str(manifest),'originals_sha256_verified':True})
  for row in rows:
   key=session+'__'+row['filename']
   if key in selected:continue
   reason=decisions.get(key,'historical_reference_only' if session.startswith('2026-11-15') else 'not_sampled_for_corner_detection')
   rejects.append({'session':session,'filename':row['filename'],'reason':reason})
 with (rp/'reject_reasons.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,['session','filename','reason']);w.writeheader();w.writerows(rejects)
 (rp/'dataset_inventory.json').write_text(json.dumps({'sessions':inventories,'total_images':sum(x['images'] for x in inventories),'new_session_inventory':json.loads((rp/'new_inventory.json').read_text())},indent=2))
 (rp/'detection_stats.json').write_text(json.dumps({'new_model_selection_scan':{'attempted':3170,'detected':500,'accepted':459},'new_final_scan':{'attempted':e['total_new_frames_detection_tested'],'detected':e['new_detected'],'accepted':e['new_accepted']},'reason_counts':e['reason_counts'],'train':r['train_count'],'validation':r['validation_count'],'holdout_all_raw_frames_tested':e['holdout_all_raw_frames_tested']},indent=2))
 scripts=Path(__file__).resolve().parent
 manifest={'scripts':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in scripts.glob('*') if p.is_file()},'final_K_unchanged_from_pre_holdout_freeze':np.allclose(K,np.array(json.loads((rp/'fit_frozen_before_holdout.json').read_text())['K'])),'verified_original_images':au['originals_total_checked']+h['all_historical_png_hashes_checked'],'status':r['status']}
 (rp/'final_manifest.json').write_text(json.dumps(manifest,indent=2));print('Summary complete',r['status'])
if __name__=='__main__':main()
