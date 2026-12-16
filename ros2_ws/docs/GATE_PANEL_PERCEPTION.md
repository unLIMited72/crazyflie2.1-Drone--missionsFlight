# 회색 판의 M1 개구부 검출 개선 — 2026-11-19

대상은 사용자가 확인한 **앞쪽 회색 판의 구멍**이다. 뒤쪽 가는 흰색 사각 링은 M2이며 M1 개구부로 사용하지 않는다.

## 실제 실패와 변경

`results/m1_m2_I2WSBe`에서는 개구부 접근 영상 1,130프레임의 유효 검출이 0회였다. `opaque_panel=false` 경로는 전역 이진화 영상에서 닫힌 안쪽/바깥쪽 사각 윤곽을 요구했다. 현장에서는 천장 조명, 판 안쪽의 복잡한 배경과 뒤쪽 링 때문에 이 조건에 맞는 후보가 나오지 않았다. 탐색을 반복한 뒤 battery_low로 FAULT가 발생했다.

새 `panel_opening` 모드는 다음을 수행한다.

1. 실제 영상의 선분을 추출하여 네 변의 교점으로 개구부 후보를 만든다. 닫힌 연결 윤곽이 없어도 후보를 만들 수 있다.
2. 최신 공유 기체 자세·위치, JSON의 개구부 위치·크기로 영상 탐색 범위를 정한다. 지도만으로 코너를 생성하지 않는다.
3. 각 변에서 관측된 선분 비율, 테두리 양쪽 명암·질감, 판 바깥 띠의 균일성을 평가한다. 배경의 가는 링과 판의 바깥 테두리를 구분하는 데 사용한다.
4. 기존 PnP 재투영·평면 방향·지도 연관 조건을 적용한다. 다른 위치의 후보가 비슷한 점수이면 선택하지 않는다.
5. 기존 5회 연속 일관 관측으로 확인한 개구부의 host odometry 위치를 다음 탐색의 기준으로 사용한다. 확인된 평면에서 0.3m 이상 달라지는 후보는 별도 배경으로 취급한다. 동일 epoch의 확인된 위치만 사용한다.

일회성 후보 검출과 통과 가능 판정은 다르다. 후보가 하나 나와도 기존 연속 관측·위치·고도·yaw 정렬 조건을 만족해야 통과한다. 속도나 종료 명령은 이 변경의 대상이 아니다.

## CLAHE 비교

CLAHE는 `clipLimit=2.0`, 타일 8×8을 비교했다. 선분 추출 영상에만 적용하고, 판의 명암·질감 점수는 원본 영상으로 계산한다. 입력 픽셀 배열이나 카메라 보정 좌표를 바꾸지 않는다.

확인된 평면의 추적을 포함한 최종 입력 재생 결과:

| 항목 | 기존 실제 설정 | 새 검출기, 원본 | 새 검출기, CLAHE 2.0 |
|---|---:|---:|---:|
| 검사 프레임 | 1,130 | 1,130 | 1,130 |
| 위치·자세 연관까지 통과한 관측 | 0 | 101 | 81 |
| 연속 관측 수가 5 이상인 관측 | 0 | 49 | 40 |
| 최대 연속 일관 관측 | 0 | 24 | 25 |
| 최초 5회 관측 프레임 | 없음 | 000452 | 000456 |
| 검출 계산 중앙값 | — | 약 31ms | 약 31ms |

CLAHE의 최초 5회 관측은 원본보다 약 0.20초 늦었다. CLAHE가 이번 데이터에서 명확한 개선을 보여주지 않아 기본값은 **꺼짐(0)**이다. 추적 위치 보정을 넣기 전 중간 비교의 관측 수는 원본 103 / CLAHE 80이었으며, 위 표는 최종 추적 포함 결과다.

이 숫자는 검출 정확도나 비행 성공률이 아니다. 모든 프레임에 독립적인 정답 주석이 있지 않다. 대표 원본 영상의 개구부 위치를 시각적으로 검토한 회귀시험을 추가했고, 뒤쪽 링으로 잘못 전환할 수 있던 실제 영상도 별도 검사했다. 약 22.3초의 접근 영상이 지난 뒤 최초 5회 일관 관측을 얻었으므로 초기 검출 지연은 여전히 한계다. 새 제어에 따른 실제 궤적과 개구부 통과 성공은 이 기록 재생으로 검증할 수 없다.

## 적용과 재현

`config/m1_m2_sequence.json`의 기본 정책:

```json
"gate_perception": {
  "mode": "panel_opening",
  "min_score": 36.0,
  "ambiguity_score_gap": 6.0,
  "clahe_clip_limit": 0.0,
  "tracked_association_m": 0.3
}
```

점수는 확률이 아닌 영상 대비·질감·선분 지지도의 휴리스틱이다. 이번 모드 설정이 없는 기존 M1 정책은 기존 검출 방식을 유지한다. M1→M2 준비기가 이 정책을 기체 설정 번들에 반영하며 다음 기존 명령이 새 인지를 사용한다.

```bash
./tools/m1_m2_from_json.sh config/mission_reference_11_19_02_27.json
# 실제 비행은 같은 명령 뒤에 --fly
```

검출·연관 재생 도구는 기체에 연결하지 않는다.

```bash
./tools/replay_gate_perception.py results/m1_m2_I2WSBe \
  --output /tmp/gate_raw_review
./tools/replay_gate_perception.py results/m1_m2_I2WSBe \
  --clahe-clip-limit 2 --output /tmp/gate_clahe_review
```

재생은 로그의 host odometry와 최근 수신 quaternion으로 상태를 재구성한다. 초기 heading은 첫 기록 quaternion을 이용하므로 실제 노드의 노출 시점 상태와 완전히 동일하지 않다. 원래 비행의 위치를 입력으로 사용하며, 새 명령에 따른 기체 운동을 재현하지 않는다.

결과 파일:

- `results/m1_m2_I2WSBe/perception_review/tracked_raw/summary.json`
- `results/m1_m2_I2WSBe/perception_review/tracked_clahe2/summary.json`
- `results/m1_m2_I2WSBe/perception_review/tracked_raw/review.png`: 주황색은 5회 미만 관측 후보, 녹색은 5회 이상 일관 관측. 색상 자체는 비행 통과 판정이 아니다.

코드: `gate_lines.py`, `perception.py`, `runtime.py`, 정책 전달용 `sequence.py`. 최종 소스의 ROS2 빌드와 해당 JSON의 번들 준비를 확인했다. 기존 전체 회귀시험 275개 통과 후, 추적 보정과 실제 영상 기반 시험을 추가 검증했다. 실제 기체 연결이나 비행은 수행하지 않았다.

## 2026-11-19: known 0.50 m clear aperture width

The user specified 0.50 m width for every gate/ring, **not** 0.50 m height.
M1/M2 bundle preparation normalizes gate widths to 0.50 m; configured heights,
marker dimensions, marker offsets, centers and paths remain unchanged. M2 ring
loading uses the same width. Width denotes the inner clear opening, not its frame.

`gate_perception.known_width_pose=true` enables a geometry-backed fallback:

- Keep the original strongly supported panel hypotheses and their free planar PnP
  first. If none associates, permit different illumination between the four sides.
- The fallback still requires measured segments on all four sides and local
  frame/interior evidence (three sides with greater interior texture, or the solid
  frame case). It does not synthesize edges from the map.
- Fit translation using undistorted corner rays, 0.50 m width, configured height,
  and the upright mapped orientation transformed by current aircraft attitude.
  Reject excessive pixel reprojection error. The fallback **assumes** mapped
  orientation; it is not an independent yaw measurement.
- Candidate aspect limits follow width/height, including 0.50 x 0.20 m openings.
- Existing association, ambiguity and five-observation confirmation remain.

M2 still identifies rings by decoded marker ID and configured above/below offset.
When a complete inner rim contour fits the same geometry within 0.15 m of the
marker-derived opening, blend marker and aperture translations equally. Ambiguous
or missing rims retain the marker measurement. Marker code width is not changed
to 0.50 m. M2 status reports `ring_width_refinements`.

Latest run `m1_m2_KNoWYp` offline replay: 1,128 saved approach images, 79 detector
outputs, 72 accepted associations, maximum 11 consistent observations; first five
at image `000689.png`. Original live run processed 1,102 images and accepted seven,
maximum two consistent. These have different frame scheduling and are not an
identical-rate benchmark. Review artifacts: `results/m1_m2_KNoWYp/width_review/`.
The first confirmed sequence was visually checked against the real panel opening.
Some isolated false hypotheses remain; width alone cannot identify a gate.
This replays recorded navigation, not the changed flight trajectory, and does not
validate real passage. M2 rim refinement has synthetic tests, not a flight result.
The telemetry interruption (`stale_A`) from the same flight is not fixed by this
perception change.

## M1 opening ArUco board

Operator-specified black code dimensions: 0.21 x 0.20 m. From the drone looking
at the panel, center offsets are ID1=(right0, up0.55), ID2=(right0.65, up0.55),
ID3=(right0.65, up0) metres, following the operator's measured layout confirmation
(top=1, upper-right=2, right=3). Center distances are 1→2=0.65 m horizontally,
2→3=0.55 m vertically, and 3→opening=0.65 m horizontally. The clear opening is
0.50 m wide and 0.53 m high. Coplanar placement and matching upright printed-code
orientation remain assumptions; `layout_assumed` retains that qualification.
Configured under gate_perception.marker_board in config/m1_m2_sequence.json.

A joint planar PnP uses decoded corners and checks reprojection, upright/map normal,
map association, and the confirmed plane. At least two distinct IDs are required
before a gate plane has been confirmed. A single marker may maintain an already
confirmed plane. An aperture/board center disagreement over 0.15 m rejects that
frame instead of blending incompatible centers. Existing five-observation gate
confirmation and crossing logic remain. This can still be biased by wrong layout.

The current route uses M2 IDs 4–8, so those rings can prefetch before handoff.
For older maps with overlapping IDs, M2 prefetch of board IDs is disabled before
activation, so the M1 board is not cached as M2 rings.
Synthetic projection/layout tests pass; actual images of the new marker board and
real passage have not been validated.

For chained passage, aligned forward velocity up to the configured gate speed
(currently 0.5 m/s) no longer has to fall below the 0.15 m/s alignment threshold.
That threshold still applies to transverse velocity; the independent vertical-speed,
position, yaw, visual confirmation and corridor checks remain. Standalone gate
missions retain the original full-speed alignment check. No dwell was added, and
the chain still hands off to M2 immediately after body clearance.
